#!/usr/bin/env python3
"""Generate dense intermediate RL checkpoints and clean learning-progression timelapse videos.

Designed so presentation/deck agents can easily re-render clean clips at any resolution,
camera, or label style without retraining:
  - Saves dense checkpoints (every ~16k steps from 0 -> 600k) under outputs/fridge_ppo/timelapse/checkpoints/
  - Evaluates every checkpoint + final 25M policy across seal forces and writes manifest.json
  - Selects 6 visually progressive stages (clumsy -> reach -> crack -> half-open -> first pass -> 25M master)
  - Renders:
      * raw_clips/*.mp4           (zero text/HUD, studio-lit 1280x720 clean clips for slides)
      * timelapse_6stage_grid.mp4 (2x3 synchronized 1920x1080 grid with minimal corner pill)
      * timelapse_6stage_seq.mp4  (sequential 1280x720 progression with minimal corner pill)
      * timelapse_summary.png     (6-panel contact sheet)

Re-render anytime (no training):
  ~/.venvs/mujoco-studio/bin/python software/whole_body_control/scripts/generate_fridge_timelapse.py --render-only
"""
from __future__ import annotations

import argparse
import json
import math
import os
import time
from collections import deque
from pathlib import Path
from typing import Any

os.environ.setdefault("MUJOCO_GL", "egl")

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import torch

from maknae_wbc.config import load_config
from maknae_wbc.envs.fridge_env import CURRICULUM_STAGES, MaknaeFridgeEnv
from maknae_wbc.rl.ppo import AsymmetricActorCritic, PPOHyperparams, ppo_update
from maknae_wbc.rl.vec_env import BatchedFridgeVecEnv
from maknae_wbc.sim.fridge_scene import FridgeSceneOverrides

FONT_MONO = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf"
FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def _font(path: str, size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


def _save_snapshot(
    path: Path,
    model: AsymmetricActorCritic,
    global_step: int,
    curriculum_level: int,
) -> None:
    torch.save(
        {
            "model_state_dict": model.state_dict(),
            "global_step": int(global_step),
            "curriculum_level": int(curriculum_level),
            "actor_obs_dim": model.actor_obs_dim,
            "critic_obs_dim": model.critic_obs_dim,
            "act_dim": model.act_dim,
            "actor_hidden": (256, 256, 128),
            "critic_hidden": (256, 256, 128),
        },
        path,
    )


def run_dense_local_training(
    ckpt_dir: Path,
    total_steps: int = 622_592,
    save_every_updates: int = 2,
    num_workers: int = 8,
    envs_per_worker: int = 4,
    rollout_steps: int = 256,
    seed: int = 42,
) -> None:
    ckpt_dir.mkdir(parents=True, exist_ok=True)
    np.random.seed(seed)
    torch.manual_seed(seed)
    device = torch.device("cpu")

    probe = MaknaeFridgeEnv(curriculum_level=0, max_episode_steps=250)
    actor_obs_dim = probe.actor_obs_dim
    critic_obs_dim = probe.critic_obs_dim
    act_dim = int(probe.action_space.shape[0])
    probe.close()

    hp = PPOHyperparams(learning_rate=3e-4, ent_coef=0.004, update_epochs=5, num_minibatches=8)
    model = AsymmetricActorCritic(actor_obs_dim, critic_obs_dim, act_dim).to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=hp.learning_rate, eps=1e-5)

    # Save step 0 (untrained random init)
    _save_snapshot(ckpt_dir / "step_000000.pt", model, 0, 0)

    envs = BatchedFridgeVecEnv(
        num_workers=num_workers,
        envs_per_worker=envs_per_worker,
        curriculum_level=0,
        max_episode_steps=250,
        seed=seed,
        fridge_free=False,
    )
    N = envs.num_envs
    T = rollout_steps
    batch_size = N * T
    num_updates = int(math.ceil(total_steps / batch_size))

    obs_buf = torch.zeros((T, N, actor_obs_dim), dtype=torch.float32)
    cobs_buf = torch.zeros((T, N, critic_obs_dim), dtype=torch.float32)
    act_buf = torch.zeros((T, N, act_dim), dtype=torch.float32)
    logp_buf = torch.zeros((T, N), dtype=torch.float32)
    rew_buf = torch.zeros((T, N), dtype=torch.float32)
    done_buf = torch.zeros((T, N), dtype=torch.float32)
    val_buf = torch.zeros((T, N), dtype=torch.float32)

    obs_np, cobs_np = envs.reset(seed=seed)
    next_obs = torch.as_tensor(obs_np, dtype=torch.float32)
    next_cobs = torch.as_tensor(cobs_np, dtype=torch.float32)
    next_done = torch.zeros(N, dtype=torch.float32)

    curriculum_level = 0
    global_step = 0
    ep_successes: deque[float] = deque(maxlen=64)
    ep_max_degs: deque[float] = deque(maxlen=64)
    t0 = time.monotonic()

    print(
        f"[timelapse-train] {num_workers}x{envs_per_worker}={N} envs | "
        f"{num_updates} updates ({num_updates * batch_size:,} steps) | save every {save_every_updates} upd",
        flush=True,
    )
    try:
        for upd in range(1, num_updates + 1):
            for t in range(T):
                global_step += N
                obs_buf[t] = next_obs
                cobs_buf[t] = next_cobs
                done_buf[t] = next_done
                with torch.no_grad():
                    action, logprob, _, value = model.get_action_and_value(next_obs, next_cobs)
                act_buf[t] = action
                logp_buf[t] = logprob
                val_buf[t] = value

                obs_next, cobs_next, rewards, terms, truncs, fin_cobs, succs, max_degs, _ = envs.step(action.numpy())
                dones = np.logical_or(terms, truncs)
                rew_step = rewards.astype(np.float32, copy=True)
                trunc_idx = np.flatnonzero(np.logical_and(truncs, np.logical_not(terms)))
                if trunc_idx.size > 0:
                    with torch.no_grad():
                        trunc_vals = model.get_value(torch.as_tensor(fin_cobs[trunc_idx], dtype=torch.float32)).numpy()
                    rew_step[trunc_idx] += hp.gamma * trunc_vals
                rew_buf[t] = torch.as_tensor(rew_step, dtype=torch.float32)
                for i in np.flatnonzero(dones):
                    ep_successes.append(1.0 if succs[i] else 0.0)
                    ep_max_degs.append(float(max_degs[i]))

                next_obs = torch.as_tensor(obs_next, dtype=torch.float32)
                next_cobs = torch.as_tensor(cobs_next, dtype=torch.float32)
                next_done = torch.as_tensor(dones, dtype=torch.float32)

            model.update_normalizers(obs_buf.reshape(-1, actor_obs_dim), cobs_buf.reshape(-1, critic_obs_dim))
            with torch.no_grad():
                next_value = model.get_value(next_cobs)
                advantages = torch.zeros_like(rew_buf)
                lastgaelam = torch.zeros(N, dtype=torch.float32)
                for t in reversed(range(T)):
                    nonterm = (1.0 - next_done) if t == T - 1 else (1.0 - done_buf[t + 1])
                    nextvalues = next_value if t == T - 1 else val_buf[t + 1]
                    delta = rew_buf[t] + hp.gamma * nextvalues * nonterm - val_buf[t]
                    lastgaelam = delta + hp.gamma * hp.gae_lambda * nonterm * lastgaelam
                    advantages[t] = lastgaelam
                returns = advantages + val_buf

            ppo_update(
                model=model,
                optimizer=optimizer,
                hp=hp,
                actor_obs=obs_buf.reshape(-1, actor_obs_dim),
                critic_obs=cobs_buf.reshape(-1, critic_obs_dim),
                actions=act_buf.reshape(-1, act_dim),
                logprobs=logp_buf.reshape(-1),
                advantages=advantages.reshape(-1),
                returns=returns.reshape(-1),
                values=val_buf.reshape(-1),
            )

            roll_sr = float(np.mean(ep_successes)) if ep_successes else 0.0
            roll_deg = float(np.mean(ep_max_degs)) if ep_max_degs else 0.0
            if len(ep_successes) >= 48 and roll_sr >= 0.72 and curriculum_level < len(CURRICULUM_STAGES) - 1:
                curriculum_level += 1
                envs.set_curriculum_level(curriculum_level)
                ep_successes.clear()
                ep_max_degs.clear()
                print(f"  *** PROMOTED -> Level {curriculum_level} at step {global_step:,} ***", flush=True)

            if upd % save_every_updates == 0 or upd == num_updates:
                _save_snapshot(ckpt_dir / f"step_{global_step:06d}.pt", model, global_step, curriculum_level)

            if upd % 6 == 0 or upd == num_updates:
                el = time.monotonic() - t0
                print(
                    f"  [upd {upd:2d}/{num_updates}] step={global_step:7,d} | lvl={curriculum_level} | "
                    f"sr={roll_sr*100:5.1f}% | deg={roll_deg:5.1f} | sps={global_step/max(el,1e-6):5.0f} | {el:.1f}s",
                    flush=True,
                )
    finally:
        envs.close()


def _load_model(ckpt_path: Path) -> tuple[AsymmetricActorCritic, int, int]:
    ck = torch.load(ckpt_path, map_location="cpu", weights_only=False)
    m = AsymmetricActorCritic(
        actor_obs_dim=int(ck["actor_obs_dim"]),
        critic_obs_dim=int(ck["critic_obs_dim"]),
        act_dim=int(ck["act_dim"]),
        actor_hidden=tuple(ck.get("actor_hidden", (256, 256, 128))),
        critic_hidden=tuple(ck.get("critic_hidden", (256, 256, 128))),
    )
    m.load_state_dict(ck["model_state_dict"])
    m.eval()
    return m, int(ck.get("global_step", 0)), int(ck.get("curriculum_level", 0))


def evaluate_snapshot(ckpt_path: Path, seal_force_n: float, max_steps: int = 160) -> dict[str, Any]:
    model, step_n, lvl = _load_model(ckpt_path)
    ov = FridgeSceneOverrides(
        magnetic_seal_force_n=seal_force_n,
        hinge_frictionloss_nm=0.40,
        hinge_closing_bias_nm=0.12,
        fridge_free=False,
        robot_init_x_m=0.55,
        robot_init_y_m=0.10,
        robot_init_yaw_rad=0.0,
    )
    env = MaknaeFridgeEnv(load_config(), curriculum_level=3, max_episode_steps=max_steps, fixed_overrides=ov)
    obs, _ = env.reset(seed=0)
    max_deg = 0.0
    min_dist = 9.9
    ok = False
    ep_steps = 0
    try:
        for i in range(max_steps):
            with torch.no_grad():
                act = model.act_mean(torch.as_tensor(obs, dtype=torch.float32).unsqueeze(0)).squeeze(0).numpy()
            obs, _, term, trunc, info = env.step(act)
            ep_steps = i + 1
            max_deg = max(max_deg, float(info["door_angle_deg"]))
            min_dist = min(min_dist, float(info["dist_lip_m"]))
            if term or trunc:
                ok = bool(info["is_success"])
                break
    finally:
        env.close()
    return {
        "ckpt": str(ckpt_path),
        "name": ckpt_path.stem,
        "global_step": step_n,
        "curriculum_level": lvl,
        "seal_force_n": seal_force_n,
        "max_door_deg": round(max_deg, 2),
        "min_dist_lip_m": round(min_dist, 4),
        "steps": ep_steps,
        "duration_s": round(ep_steps * 0.04, 2),
        "is_success": ok,
    }


def pick_six_progressive_stages(records: list[dict[str, Any]], final_rec: dict[str, Any]) -> list[dict[str, Any]]:
    """Select 6 distinct progressive stages from untrained -> master without duplicates."""
    # records sorted by global_step ascending (excluding final 25M)
    recs = sorted(records, key=lambda r: r["global_step"])
    picked: list[dict[str, Any]] = []
    used_paths: set[str] = set()

    def choose_best(cands: list[dict[str, Any]], key_fn) -> dict[str, Any] | None:
        avail = [c for c in cands if c["ckpt"] not in used_paths]
        if not avail:
            return None
        best = min(avail, key=key_fn)
        used_paths.add(best["ckpt"])
        return best

    # Stage 1: Step 0 untrained
    s0 = choose_best(recs, lambda r: r["global_step"])
    if s0:
        picked.append(s0)

    # Stage 2: Early exploration / touching pocket (deg 1..15 or ~40k-80k)
    s1 = choose_best(
        [r for r in recs if r["global_step"] > 0 and r["max_door_deg"] < 20.0],
        lambda r: (abs(r["max_door_deg"] - 8.0), abs(r["min_dist_lip_m"] - 0.04)),
    )
    if s1 is None:
        s1 = choose_best([r for r in recs if r["global_step"] > 0], lambda r: abs(r["global_step"] - 49_152))
    if s1:
        picked.append(s1)

    # Stage 3: Seal cracked / partial open (~25..55 deg)
    s2 = choose_best(
        [r for r in recs if r["global_step"] > (s1["global_step"] if s1 else 0)],
        lambda r: abs(r["max_door_deg"] - 35.0),
    )
    if s2:
        picked.append(s2)

    # Stage 4: Deep partial / near-open (~55..82 deg)
    s3 = choose_best(
        [r for r in recs if r["global_step"] > (s2["global_step"] if s2 else 0)],
        lambda r: abs(r["max_door_deg"] - 68.0),
    )
    if s3:
        picked.append(s3)

    # Stage 5: First slower/rougher full opening (~85..95 deg, first success or latest local)
    succs = [r for r in recs if r["is_success"] and r["global_step"] > (s3["global_step"] if s3 else 0)]
    if succs:
        s4 = choose_best(succs, lambda r: r["global_step"])  # earliest genuine success!
    else:
        s4 = choose_best(
            [r for r in recs if r["global_step"] > (s3["global_step"] if s3 else 0)],
            lambda r: -r["max_door_deg"],
        )
    if s4:
        picked.append(s4)

    # Fill if fewer than 5 before final
    while len(picked) < 5:
        nxt = choose_best(recs, lambda r: -r["global_step"])
        if nxt is None:
            break
        picked.append(nxt)

    picked.sort(key=lambda r: r["global_step"])
    picked.append(final_rec)
    return picked


def _fmt_steps(step: int) -> str:
    if step == 0:
        return "0 (Random)"
    if step >= 1_000_000:
        return f"{step / 1_000_000:.1f}M"
    return f"{step // 1000}k"


def add_minimal_pill(
    frame: np.ndarray,
    text: str,
    accent: tuple[int, int, int] = (56, 189, 248),
    font_size: int = 22,
) -> np.ndarray:
    img = Image.fromarray(frame).convert("RGBA")
    ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    f = _font(FONT_MONO, font_size)
    bb = d.textbbox((0, 0), text, font=f)
    tw, th = bb[2] - bb[0], bb[3] - bb[1]
    pad_x, pad_y = 14, 8
    x0, y0 = 16, 14
    d.rounded_rectangle(
        [x0, y0, x0 + tw + 2 * pad_x, y0 + th + 2 * pad_y],
        radius=10,
        fill=(12, 17, 26, 200),
        outline=(*accent, 210),
        width=2,
    )
    d.text((x0 + pad_x, y0 + pad_y - 1), text, font=f, fill=(241, 245, 249, 255))
    return np.asarray(Image.alpha_composite(img, ov).convert("RGB"))


def render_clean_clip(
    ckpt_path: Path,
    seal_force_n: float,
    camera: str = "iso_view",
    width: int = 1280,
    height: int = 720,
    max_steps: int = 140,
) -> tuple[list[np.ndarray], list[float], bool]:
    model, _, _ = _load_model(ckpt_path)
    ov = FridgeSceneOverrides(
        magnetic_seal_force_n=seal_force_n,
        hinge_frictionloss_nm=0.40,
        hinge_closing_bias_nm=0.12,
        fridge_free=False,
        robot_init_x_m=0.55,
        robot_init_y_m=0.10,
        robot_init_yaw_rad=0.0,
    )
    env = MaknaeFridgeEnv(load_config(), curriculum_level=3, max_episode_steps=max_steps, fixed_overrides=ov)
    obs, _ = env.reset(seed=0)
    ren = mujoco.Renderer(env.backend.model, height=height, width=width)
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = False
    opt.geomgroup[0] = True
    opt.geomgroup[2] = True

    frames: list[np.ndarray] = []
    degs: list[float] = []
    ok = False
    try:
        for _ in range(max_steps):
            with torch.no_grad():
                act = model.act_mean(torch.as_tensor(obs, dtype=torch.float32).unsqueeze(0)).squeeze(0).numpy()
            obs, _, term, trunc, info = env.step(act)
            ren.update_scene(env.backend.data, camera=camera, scene_option=opt)
            frames.append(ren.render().copy())
            degs.append(float(info["door_angle_deg"]))
            if term or trunc:
                ok = bool(info["is_success"])
                break
    finally:
        ren.close()
        env.close()
    return frames, degs, ok


def main() -> None:
    default_out = Path(__file__).resolve().parents[1] / "outputs" / "fridge_ppo"
    parser = argparse.ArgumentParser(description="Generate dense checkpoints and clean timelapse progression videos.")
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=default_out / "timelapse",
    )
    parser.add_argument(
        "--final-ckpt",
        type=Path,
        default=default_out / "latest_policy.pt",
    )
    parser.add_argument("--total-steps", type=int, default=622_592)
    parser.add_argument("--save-every-updates", type=int, default=2)
    parser.add_argument("--seal-force", type=float, default=None, help="Fixed seal force [N]; auto-picks best progression if omitted")
    parser.add_argument("--camera", type=str, default="iso_view")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--render-only", action="store_true", help="Skip training and re-render from existing checkpoints")
    args = parser.parse_args()

    out_dir: Path = args.out_dir
    ckpt_dir = out_dir / "checkpoints"
    raw_dir = out_dir / "raw_clips"
    out_dir.mkdir(parents=True, exist_ok=True)
    raw_dir.mkdir(parents=True, exist_ok=True)

    t0 = time.monotonic()
    if not args.render_only:
        run_dense_local_training(
            ckpt_dir=ckpt_dir,
            total_steps=args.total_steps,
            save_every_updates=args.save_every_updates,
        )

    ckpts = sorted(ckpt_dir.glob("step_*.pt"))
    if not ckpts:
        raise FileNotFoundError(f"No checkpoints found in {ckpt_dir}. Run without --render-only first.")

    # Auto-pick the seal force (12N / 16N / 22N) that shows the smoothest gradual staircase
    candidate_seals = [args.seal_force] if args.seal_force is not None else [12.0, 16.0, 22.0]
    best_seal = candidate_seals[0]
    best_score = -1e9
    all_evals_by_seal: dict[str, list[dict[str, Any]]] = {}
    chosen_six: list[dict[str, Any]] = []

    print("\n=== Evaluating dense checkpoints for progression staircase ===", flush=True)
    for sf in candidate_seals:
        recs = [evaluate_snapshot(c, seal_force_n=sf) for c in ckpts]
        frec = evaluate_snapshot(args.final_ckpt, seal_force_n=sf)
        six = pick_six_progressive_stages(recs, frec)
        degs = [x["max_door_deg"] for x in six]
        # Reward smooth spread across [0, 10, 35, 68, 88, 104] + monotonic increase + realistic seal force
        targets = [0.0, 10.0, 35.0, 68.0, 88.0, 104.0]
        err = sum(abs(d - t) for d, t in zip(degs, targets))
        mono_bonus = 20.0 if all(degs[i] <= degs[i + 1] + 2.0 for i in range(5)) else 0.0
        # Slight preference for higher seal force (16N / 22N) if staircase is equally clear
        score = mono_bonus - err + 0.6 * sf
        print(f"  seal={sf:4.1f} N -> 6-stage degs={[round(d,1) for d in degs]} (steps={[_fmt_steps(x['global_step']) for x in six]}) | score={score:.1f}")
        all_evals_by_seal[f"{sf:.1f}N"] = recs + [frec]
        if score > best_score:
            best_score = score
            best_seal = sf
            chosen_six = six

    print(f"\n>>> Selected seal={best_seal:.1f} N for 6-stage timelapse:", flush=True)
    for idx, st in enumerate(chosen_six, 1):
        print(
            f"  Stage {idx}: step={st['global_step']:10,d} ({_fmt_steps(st['global_step']):>10s}) | "
            f"max_deg={st['max_door_deg']:5.1f} deg | t={st['duration_s']:.2f}s | ok={st['is_success']}"
        )

    # Render clean zero-text raw clips + labeled sequential & 2x3 grid
    raw_seqs: list[list[np.ndarray]] = []
    deg_seqs: list[list[float]] = []
    ok_flags: list[bool] = []
    manifest_stages: list[dict[str, Any]] = []

    print(f"\n=== Rendering 6 clean raw clips ({args.width}x{args.height}, camera={args.camera}) ===", flush=True)
    for idx, st in enumerate(chosen_six, 1):
        frames, degs, ok = render_clean_clip(
            Path(st["ckpt"]),
            seal_force_n=best_seal,
            camera=args.camera,
            width=args.width,
            height=args.height,
            max_steps=130,
        )
        raw_seqs.append(frames)
        deg_seqs.append(degs)
        ok_flags.append(ok)

        raw_name = f"stage_{idx:02d}_step_{st['global_step']:08d}_raw.mp4"
        raw_path = raw_dir / raw_name
        # Hold final frame 0.6s cleanly
        padded = frames + [frames[-1]] * 15
        imageio.mimsave(str(raw_path), padded, fps=25, codec="libx264", quality=8, macro_block_size=1)
        manifest_stages.append({**st, "stage": idx, "label": _fmt_steps(st["global_step"]), "raw_clip": str(raw_path)})
        print(f"  Saved raw clip: {raw_name} ({len(padded)} frames)", flush=True)

    # 1) Minimal-pill sequential video (1280x720)
    seq_frames: list[np.ndarray] = []
    for idx, (st, frames, degs, ok) in enumerate(zip(chosen_six, raw_seqs, deg_seqs, ok_flags), 1):
        lbl = _fmt_steps(st["global_step"])
        acc = (34, 197, 94) if ok else (250, 204, 21)
        labeled = [
            add_minimal_pill(f, f"Stage {idx}/6  |  Step {lbl}  |  {dg:4.1f} deg", accent=acc, font_size=22)
            for f, dg in zip(frames, degs)
        ]
        seq_frames.extend(labeled)
        seq_frames.extend([labeled[-1]] * 18)
    seq_path = out_dir / "timelapse_6stage_seq.mp4"
    imageio.mimsave(str(seq_path), seq_frames, fps=25, codec="libx264", quality=8, macro_block_size=1)

    # 2) 2x3 synchronized comparison grid (1920x1080 -> each tile 640x540 or 640x360 -> 1920x720 exact 16:9 tiles!)
    tile_w, tile_h = 640, 360  # 3x640=1920, 2x360=720 (exact 16:9 aspect ratio, zero distortion!)
    max_len = max(len(f) for f in raw_seqs) + 20
    grid_frames: list[np.ndarray] = []
    for t_i in range(max_len):
        canvas = Image.new("RGB", (tile_w * 3, tile_h * 2), (12, 17, 26))
        for k, (st, frames, degs, ok) in enumerate(zip(chosen_six, raw_seqs, deg_seqs, ok_flags)):
            fi = min(t_i, len(frames) - 1)
            tile = np.asarray(Image.fromarray(frames[fi]).resize((tile_w, tile_h), Image.Resampling.LANCZOS))
            lbl = _fmt_steps(st["global_step"])
            dg = degs[fi]
            done_ok = ok and fi == len(frames) - 1
            acc = (34, 197, 94) if done_ok else ((56, 189, 248) if dg >= 15.0 else (148, 163, 184))
            tile = add_minimal_pill(tile, f"Step {lbl}  |  {dg:4.1f} deg", accent=acc, font_size=16)
            r, c = divmod(k, 3)
            canvas.paste(Image.fromarray(tile), (c * tile_w, r * tile_h))
        # Crisp subtle grid dividers
        dr = ImageDraw.Draw(canvas)
        dr.line([(tile_w, 0), (tile_w, tile_h * 2)], fill=(15, 23, 42), width=3)
        dr.line([(tile_w * 2, 0), (tile_w * 2, tile_h * 2)], fill=(15, 23, 42), width=3)
        dr.line([(0, tile_h), (tile_w * 3, tile_h)], fill=(15, 23, 42), width=3)
        grid_frames.append(np.asarray(canvas))
    grid_path = out_dir / "timelapse_6stage_grid.mp4"
    imageio.mimsave(str(grid_path), grid_frames, fps=25, codec="libx264", quality=8, macro_block_size=1)

    # Save final-frame 2x3 contact sheet
    sheet_path = out_dir / "timelapse_summary.png"
    Image.fromarray(grid_frames[-1]).save(sheet_path)

    # Write machine-readable manifest for deck-building agents
    manifest = {
        "created_at": time.strftime("%Y-%m-%d %H:%M:%S %Z"),
        "selected_seal_force_n": best_seal,
        "camera": args.camera,
        "resolution": [args.width, args.height],
        "checkpoints_dir": str(ckpt_dir),
        "raw_clips_dir": str(raw_dir),
        "grid_video": str(grid_path),
        "sequential_video": str(seq_path),
        "summary_sheet": str(sheet_path),
        "rerender_command": (
            f"~/.venvs/mujoco-studio/bin/python {Path(__file__).resolve()} "
            f"--render-only --seal-force {best_seal} --camera iso_view --width 1280 --height 720"
        ),
        "selected_6_stages": manifest_stages,
        "all_evaluated_checkpoints": all_evals_by_seal,
    }
    manifest_path = out_dir / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False))

    print(f"\nALL TIMELAPSE ASSETS READY in {time.monotonic() - t0:.1f}s!", flush=True)
    print(f"  2x3 Grid MP4      : {grid_path}")
    print(f"  Sequential MP4    : {seq_path}")
    print(f"  Clean Raw Clips   : {raw_dir}")
    print(f"  Dense Checkpoints : {ckpt_dir} ({len(ckpts)} files)")
    print(f"  Manifest JSON     : {manifest_path}")


if __name__ == "__main__":
    main()
