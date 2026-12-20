#!/usr/bin/env python3
"""Query W&B API for Maknae Mini-Fridge RL run progress without opening a browser."""

from __future__ import annotations

import argparse
import sys
from datetime import datetime, timezone

import wandb


def _fmt(val: object, fmt: str = ".2f", default: str = "-") -> str:
    if val is None:
        return default
    try:
        return format(float(val), fmt)
    except (TypeError, ValueError):
        return str(val)


def main() -> None:
    parser = argparse.ArgumentParser(description="Check Maknae W&B training runs via API.")
    parser.add_argument("--project", type=str, default="maknae-fridge-wbc")
    parser.add_argument("--entity", type=str, default=None)
    parser.add_argument("--limit", type=int, default=5)
    parser.add_argument("--tail", type=int, default=8, help="Recent history rows for latest run")
    args = parser.parse_args()

    api = wandb.Api(timeout=20)
    entity = args.entity or api.default_entity
    path = f"{entity}/{args.project}"
    runs = list(api.runs(path, order="-created_at", per_page=args.limit))[: args.limit]
    if not runs:
        print(f"No runs found in {path}")
        sys.exit(0)

    print(f"=== W&B Project: {path} (latest {len(runs)} runs) ===")
    for r in runs:
        s = dict(r.summary)
        step = s.get("global_step") or s.get("train/step") or s.get("_step") or 0
        total_steps = (r.config or {}).get("total_steps", 25_000_000)
        sps = s.get("train/sps")
        lvl = s.get("train/curriculum_level")
        sr = s.get("train/success_rate")
        deg = s.get("train/mean_max_door_deg")
        tau = s.get("train/mean_peak_arm_tau_pct")
        kl = s.get("ppo/approx_kl")
        runtime_s = s.get("_runtime") or 0.0
        eta_str = "-"
        if sps and float(sps) > 1.0 and total_steps and float(total_steps) > float(step):
            rem_s = (float(total_steps) - float(step)) / float(sps)
            eta_str = f"{rem_s / 60.0:.1f} min ({rem_s / 3600.0:.2f} hr)"

        sr_str = f"{float(sr) * 100:.1f}%" if sr is not None else "-"
        print(
            f"- {r.name} ({r.id}) | state={r.state} | runtime={float(runtime_s)/60.0:.1f}m\n"
            f"  step={int(step):,}/{int(total_steps):,} | sps={_fmt(sps, '.0f')} | ETA={eta_str}\n"
            f"  lvl={lvl} | sr={sr_str} | door={_fmt(deg, '.1f')} deg | tau={_fmt(tau, '.1f')}% | kl={_fmt(kl, '.4f')}"
        )
        e_full_sr = s.get("eval_full_stage3/success_rate")
        e_full_deg = s.get("eval_full_stage3/mean_max_deg")
        e_cur_sr = s.get("eval_cur/success_rate")
        e_cur_deg = s.get("eval_cur/mean_max_deg")
        if e_full_sr is not None or e_cur_sr is not None:
            ef_sr = f"{float(e_full_sr) * 100:.1f}%" if e_full_sr is not None else "-"
            ec_sr = f"{float(e_cur_sr) * 100:.1f}%" if e_cur_sr is not None else "-"
            print(
                f"  eval_cur sr={ec_sr}, door={_fmt(e_cur_deg, '.1f')} deg | "
                f"eval_full_stage3 sr={ef_sr}, door={_fmt(e_full_deg, '.1f')} deg"
            )

    latest = runs[0]
    print(f"\n=== Latest run `{latest.name}` ({latest.state}) recent trend ===")
    rows = list(latest.scan_history(page_size=500))
    train_rows = [row for row in rows if row.get("train/sps") is not None]
    eval_rows = [row for row in rows if row.get("eval_cur/success_rate") is not None or row.get("eval_full_stage3/success_rate") is not None]
    if not train_rows:
        print("  (no logged rows yet — job may still be starting/initializing)")
        return

    # Compute actual wall-clock throughput from recent rows if available.
    if len(train_rows) >= 2:
        dt = float(train_rows[-1].get("_runtime", 0.0)) - float(train_rows[0].get("_runtime", 0.0))
        ds = float(train_rows[-1].get("global_step", 0.0)) - float(train_rows[0].get("global_step", 0.0))
        if dt > 1.0 and ds > 0:
            eff_sps = ds / dt
            total_steps = float((latest.config or {}).get("total_steps", 25_000_000))
            rem = max(0.0, total_steps - float(train_rows[-1].get("global_step", 0.0)))
            print(
                f"  Effective wall-clock speed (incl. eval): {eff_sps:,.0f} steps/s | "
                f"Wall-clock ETA to {int(total_steps):,}: {rem / eff_sps / 60.0:.1f} min "
                f"({rem / eff_sps / 3600.0:.2f} hr)"
            )

    for row in train_rows[-args.tail :]:
        st = int(row.get("global_step", 0))
        sp = _fmt(row.get("train/sps"), ".0f")
        lv = row.get("train/curriculum_level", "-")
        sr = row.get("train/success_rate")
        sr_s = f"{float(sr)*100:5.1f}%" if sr is not None else "    -"
        dg = _fmt(row.get("train/mean_max_door_deg"), "5.1f")
        ta = _fmt(row.get("train/mean_peak_arm_tau_pct"), "5.1f")
        ret = _fmt(row.get("train/episode_return"), "6.1f")
        kl = _fmt(row.get("ppo/approx_kl"), ".4f")
        rt = float(row.get("_runtime", 0.0)) / 60.0
        print(
            f"  t={rt:6.1f}m | step={st:10,d} | sps={sp:>5} | lvl={lv} | sr={sr_s} | door={dg} deg | tau={ta}% | ret={ret} | kl={kl}"
        )

    if eval_rows:
        print("\n=== Eval checkpoints ===")
        for er in eval_rows[-5:]:
            st = int(er.get("global_step", 0))
            ec_sr = f"{float(er['eval_cur/success_rate'])*100:5.1f}%" if er.get("eval_cur/success_rate") is not None else "    -"
            ec_dg = _fmt(er.get("eval_cur/mean_max_deg"), "5.1f")
            ef_sr = f"{float(er['eval_full_stage3/success_rate'])*100:5.1f}%" if er.get("eval_full_stage3/success_rate") is not None else "    -"
            ef_dg = _fmt(er.get("eval_full_stage3/mean_max_deg"), "5.1f")
            ef_ta = _fmt(er.get("eval_full_stage3/mean_peak_tau_pct"), "5.1f")
            print(
                f"  step={st:10,d} | cur: sr={ec_sr} door={ec_dg} deg | full(16-28N): sr={ef_sr} door={ef_dg} deg tau={ef_ta}%"
            )

    now = datetime.now(timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M:%S %Z")
    print(f"\nChecked at {now}")


if __name__ == "__main__":
    main()
