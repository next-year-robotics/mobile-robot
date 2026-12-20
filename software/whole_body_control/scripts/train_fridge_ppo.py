#!/usr/bin/env python3
"""Train Maknae Whole-Body Mini-Fridge Opening Policy with Asymmetric PPO.

Uses BatchedFridgeVecEnv (num_workers x envs_per_worker) matching CPU core count
1-to-1 with zero Gymnasium dict-pickling overhead, paired with PyTorch Asymmetric
Actor-Critic PPO on GPU (Seraph RTX 3090) or CPU.

Videos are OFF by default during training so 99% of wall-clock time goes to RL
physics/updates; milestone checkpoints (ckpt_level_*.pt, best_policy.pt, and
RPi5 pure-NumPy actor_deploy.npz) are saved for offline full-HD rendering via
scripts/eval_fridge_policy.py.
"""
from __future__ import annotations

import argparse
import os
import time
from collections import deque
from pathlib import Path
from typing import Any

os.environ.setdefault("MUJOCO_GL", "egl")

import imageio.v2 as imageio
import numpy as np
import torch
from torch.utils.tensorboard import SummaryWriter

from maknae_wbc.envs.fridge_env import CURRICULUM_STAGES, MaknaeFridgeEnv
from maknae_wbc.rl.ppo import AsymmetricActorCritic, PPOHyperparams, ppo_update
from maknae_wbc.rl.vec_env import BatchedFridgeVecEnv


@torch.no_grad()
def evaluate_policy(
    model: AsymmetricActorCritic,
    device: torch.device,
    curriculum_level: int,
    n_episodes: int = 8,
    max_episode_steps: int = 250,
    seed: int = 9000,
    video_path: Path | None = None,
) -> dict[str, float]:
    model.eval()
    env = MaknaeFridgeEnv(
        curriculum_level=curriculum_level,
        max_episode_steps=max_episode_steps,
        render_mode="rgb_array" if video_path is not None else None,
    )
    successes: list[float] = []
    max_angles: list[float] = []
    peak_taus: list[float] = []
    ep_returns: list[float] = []
    frames: list[np.ndarray] = []

    try:
        for ep in range(n_episodes):
            obs, _ = env.reset(seed=seed + ep)
            done = False
            ep_ret = 0.0
            last_info: dict[str, Any] = {}
            step_i = 0
            while not done:
                obs_t = torch.as_tensor(obs, dtype=torch.float32, device=device).unsqueeze(0)
                act = model.act_mean(obs_t).squeeze(0).cpu().numpy()
                obs, rew, term, trunc, last_info = env.step(act)
                ep_ret += float(rew)
                done = bool(term or trunc)
                if video_path is not None and ep == 0 and step_i % 2 == 0:
                    try:
                        frame = env.render()
                        if frame is not None:
                            frames.append(frame)
                    except Exception:  # noqa: BLE001
                        video_path = None
                step_i += 1
            successes.append(1.0 if last_info.get("is_success", False) else 0.0)
            max_angles.append(float(last_info.get("max_door_angle_deg", 0.0)))
            peak_taus.append(float(last_info.get("peak_arm_torque_ratio", 0.0)))
            ep_returns.append(ep_ret)
    finally:
        env.close()

    if video_path is not None and frames:
        video_path.parent.mkdir(parents=True, exist_ok=True)
        imageio.mimsave(str(video_path), frames, fps=15)

    model.train()
    return {
        "success_rate": float(np.mean(successes)),
        "mean_max_deg": float(np.mean(max_angles)),
        "mean_peak_tau_pct": float(100.0 * np.mean(peak_taus)),
        "mean_return": float(np.mean(ep_returns)),
    }


def save_checkpoint(
    path: Path,
    model: AsymmetricActorCritic,
    optimizer: torch.optim.Optimizer,
    global_step: int,
    update_idx: int,
    curriculum_level: int,
    best_score: float,
    args_dict: dict[str, Any],
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    torch.save(
        {
            "model_state_dict": model.state_dict(),
            "optimizer_state_dict": optimizer.state_dict(),
            "actor_obs_dim": model.actor_obs_dim,
            "critic_obs_dim": model.critic_obs_dim,
            "act_dim": model.act_dim,
            "actor_hidden": model.actor_hidden,
            "critic_hidden": model.critic_hidden,
            "global_step": global_step,
            "update_idx": update_idx,
            "curriculum_level": curriculum_level,
            "best_score": best_score,
            "args": args_dict,
        },
        path,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Train Asymmetric PPO for Maknae Mini-Fridge Opening")
    parser.add_argument("--total-steps", type=int, default=25_000_000)
    parser.add_argument("--num-workers", type=int, default=8, help="OS worker processes (match Slurm CPU cores)")
    parser.add_argument("--envs-per-worker", type=int, default=4, help="MuJoCo envs stepped sequentially per worker")
    parser.add_argument("--rollout-steps", type=int, default=256)
    parser.add_argument("--max-episode-steps", type=int, default=250)
    parser.add_argument("--start-curriculum", type=int, default=0)
    parser.add_argument("--promote-threshold", type=float, default=0.72)
    parser.add_argument("--promote-window", type=int, default=64)
    parser.add_argument("--lr", type=float, default=3e-4)
    parser.add_argument("--ent-coef", type=float, default=0.004)
    parser.add_argument("--update-epochs", type=int, default=5)
    parser.add_argument("--num-minibatches", type=int, default=8)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--device", type=str, default="auto", choices=["auto", "cpu", "cuda"])
    parser.add_argument("--out-dir", type=Path, default=Path("outputs/fridge_ppo"))
    parser.add_argument("--eval-interval", type=int, default=100, help="Evaluate every N PPO updates")
    parser.add_argument("--eval-episodes", type=int, default=8)
    parser.add_argument("--record-video", action="store_true", help="Record eval MP4 videos during training (off by default)")
    parser.add_argument("--fridge-free", action="store_true", help="Allow fridge carcass to move on rubber feet")
    parser.add_argument("--resume", type=Path, default=None, help="Resume from checkpoint .pt")
    parser.add_argument("--wandb", action="store_true", help="Enable Weights & Biases logging")
    parser.add_argument("--wandb-project", type=str, default="maknae-fridge-wbc")
    args = parser.parse_args()

    np.random.seed(args.seed)
    torch.manual_seed(args.seed)
    device = torch.device("cuda" if (args.device == "auto" and torch.cuda.is_available()) else ("cpu" if args.device == "auto" else args.device))

    out_dir: Path = args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    writer = SummaryWriter(log_dir=str(out_dir / "tb"))

    wandb_run = None
    if args.wandb:
        try:
            import wandb  # type: ignore[import-not-found]

            wb_cfg = dict(vars(args))
            wb_cfg["reward_version"] = MaknaeFridgeEnv.REWARD_VERSION
            wandb_run = wandb.init(project=args.wandb_project, config=wb_cfg, dir=str(out_dir))
            if wandb_run is not None and getattr(wandb_run, "url", None):
                print(f"[wandb] Live dashboard: {wandb_run.url}", flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f"[warn] W&B init failed ({exc}); continuing with TensorBoard only.", flush=True)

    probe = MaknaeFridgeEnv(curriculum_level=args.start_curriculum, max_episode_steps=args.max_episode_steps)
    actor_obs_dim = probe.actor_obs_dim
    critic_obs_dim = probe.critic_obs_dim
    act_dim = int(probe.action_space.shape[0])
    probe.close()

    hp = PPOHyperparams(
        learning_rate=args.lr,
        ent_coef=args.ent_coef,
        update_epochs=args.update_epochs,
        num_minibatches=args.num_minibatches,
    )
    model = AsymmetricActorCritic(actor_obs_dim, critic_obs_dim, act_dim).to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=hp.learning_rate, eps=1e-5)

    global_step = 0
    start_update = 1
    curriculum_level = int(args.start_curriculum)
    best_score = -1e9

    if args.resume is not None and args.resume.exists():
        ckpt = torch.load(args.resume, map_location=device, weights_only=False)
        model.load_state_dict(ckpt["model_state_dict"])
        optimizer.load_state_dict(ckpt["optimizer_state_dict"])
        global_step = int(ckpt.get("global_step", 0))
        curriculum_level = int(ckpt.get("curriculum_level", curriculum_level))
        best_score = float(ckpt.get("best_score", best_score))
        print(f"[resume] Loaded {args.resume} at step={global_step:,} level={curriculum_level}", flush=True)

    envs = BatchedFridgeVecEnv(
        num_workers=args.num_workers,
        envs_per_worker=args.envs_per_worker,
        curriculum_level=curriculum_level,
        max_episode_steps=args.max_episode_steps,
        seed=args.seed,
        fridge_free=args.fridge_free,
    )

    N = envs.num_envs
    T = args.rollout_steps
    batch_size = N * T
    remaining_steps = max(batch_size, args.total_steps - global_step)
    num_updates = int(np.ceil(remaining_steps / batch_size))

    print(
        f"[train] Maknae Mini-Fridge Asymmetric PPO (Fast Batched) | device={device} | "
        f"workers={args.num_workers} x {args.envs_per_worker} = {N} envs x T={T} (batch={batch_size}) | "
        f"step={global_step:,} -> {args.total_steps:,} ({num_updates} updates) | video={args.record_video}",
        flush=True,
    )

    obs_buf = torch.zeros((T, N, actor_obs_dim), dtype=torch.float32, device=device)
    cobs_buf = torch.zeros((T, N, critic_obs_dim), dtype=torch.float32, device=device)
    act_buf = torch.zeros((T, N, act_dim), dtype=torch.float32, device=device)
    logp_buf = torch.zeros((T, N), dtype=torch.float32, device=device)
    rew_buf = torch.zeros((T, N), dtype=torch.float32, device=device)
    done_buf = torch.zeros((T, N), dtype=torch.float32, device=device)
    val_buf = torch.zeros((T, N), dtype=torch.float32, device=device)

    obs_np, cobs_np = envs.reset(seed=args.seed)
    next_obs = torch.as_tensor(obs_np, dtype=torch.float32, device=device)
    next_cobs = torch.as_tensor(cobs_np, dtype=torch.float32, device=device)
    next_done = torch.zeros(N, dtype=torch.float32, device=device)

    ep_successes: deque[float] = deque(maxlen=args.promote_window)
    ep_max_degs: deque[float] = deque(maxlen=args.promote_window)
    ep_peak_taus: deque[float] = deque(maxlen=args.promote_window)
    ep_returns_cur = np.zeros(N, dtype=np.float64)
    ep_returns_done: deque[float] = deque(maxlen=args.promote_window)
    t_start = time.monotonic()

    try:
        for update in range(start_update, num_updates + 1):
            t_u0 = time.monotonic()
            for t in range(T):
                global_step += N
                obs_buf[t] = next_obs
                cobs_buf[t] = next_cobs
                done_buf[t] = next_done

                with torch.no_grad():
                    action, logprob, _, value = model.get_action_and_value(next_obs, next_cobs)
                    val_buf[t] = value
                act_buf[t] = action
                logp_buf[t] = logprob

                (
                    step_obs,
                    step_cobs,
                    step_rew,
                    step_term,
                    step_trunc,
                    fin_cobs,
                    fin_succ,
                    fin_deg,
                    fin_tau,
                ) = envs.step(action.cpu().numpy())

                step_rew_arr = step_rew.astype(np.float64)
                ep_returns_cur += step_rew_arr

                dones = np.logical_or(step_term, step_trunc)
                if np.any(dones):
                    trunc_only = np.logical_and(step_trunc, np.logical_not(step_term))
                    if np.any(trunc_only):
                        t_idx = np.where(trunc_only)[0]
                        with torch.no_grad():
                            fc_t = torch.as_tensor(fin_cobs[t_idx], dtype=torch.float32, device=device)
                            v_boot = model.get_value(fc_t).cpu().numpy()
                        step_rew_arr[t_idx] += hp.gamma * v_boot
                    for idx in np.where(dones)[0]:
                        ep_returns_done.append(float(ep_returns_cur[idx]))
                        ep_returns_cur[idx] = 0.0
                        ep_successes.append(1.0 if fin_succ[idx] else 0.0)
                        ep_max_degs.append(float(fin_deg[idx]))
                        ep_peak_taus.append(float(fin_tau[idx]))

                rew_buf[t] = torch.as_tensor(step_rew_arr, dtype=torch.float32, device=device)
                next_obs = torch.as_tensor(step_obs, dtype=torch.float32, device=device)
                next_cobs = torch.as_tensor(step_cobs, dtype=torch.float32, device=device)
                next_done = torch.as_tensor(dones, dtype=torch.float32, device=device)

            model.update_normalizers(obs_buf, cobs_buf)

            with torch.no_grad():
                next_value = model.get_value(next_cobs)
                advantages = torch.zeros_like(rew_buf)
                lastgaelam = torch.zeros(N, dtype=torch.float32, device=device)
                for t in reversed(range(T)):
                    if t == T - 1:
                        nonterm = 1.0 - next_done
                        nextvalues = next_value
                    else:
                        nonterm = 1.0 - done_buf[t + 1]
                        nextvalues = val_buf[t + 1]
                    delta = rew_buf[t] + hp.gamma * nextvalues * nonterm - val_buf[t]
                    lastgaelam = delta + hp.gamma * hp.gae_lambda * nonterm * lastgaelam
                    advantages[t] = lastgaelam
                returns = advantages + val_buf

            stats = ppo_update(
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

            sps = batch_size / max(1e-6, time.monotonic() - t_u0)
            roll_sr = float(np.mean(ep_successes)) if ep_successes else 0.0
            roll_deg = float(np.mean(ep_max_degs)) if ep_max_degs else 0.0
            roll_tau = float(100.0 * np.mean(ep_peak_taus)) if ep_peak_taus else 0.0
            roll_ret = float(np.mean(ep_returns_done)) if ep_returns_done else 0.0

            # Automatic curriculum promotion + milestone checkpoint save
            if (
                len(ep_successes) >= min(48, args.promote_window)
                and roll_sr >= args.promote_threshold
                and curriculum_level < len(CURRICULUM_STAGES) - 1
            ):
                save_checkpoint(
                    out_dir / f"ckpt_level_{curriculum_level}.pt",
                    model,
                    optimizer,
                    global_step,
                    update,
                    curriculum_level,
                    best_score,
                    vars(args),
                )
                curriculum_level += 1
                envs.set_curriculum_level(curriculum_level)
                ep_successes.clear()
                ep_max_degs.clear()
                ep_peak_taus.clear()
                st_new = CURRICULUM_STAGES[curriculum_level]
                print(
                    f"*** [CURRICULUM PROMOTED -> LEVEL {curriculum_level}] "
                    f"seal={st_new.seal_force_range_n} N, step={global_step:,} ***",
                    flush=True,
                )

            writer.add_scalar("train/sps", sps, global_step)
            writer.add_scalar("train/curriculum_level", curriculum_level, global_step)
            writer.add_scalar("train/success_rate", roll_sr, global_step)
            writer.add_scalar("train/mean_max_door_deg", roll_deg, global_step)
            writer.add_scalar("train/mean_peak_arm_tau_pct", roll_tau, global_step)
            writer.add_scalar("train/episode_return", roll_ret, global_step)
            for k, v in stats.items():
                writer.add_scalar(f"ppo/{k}", v, global_step)

            if wandb_run is not None:
                wandb_run.log(
                    {
                        "global_step": global_step,
                        "train/sps": sps,
                        "train/curriculum_level": curriculum_level,
                        "train/success_rate": roll_sr,
                        "train/mean_max_door_deg": roll_deg,
                        "train/mean_peak_arm_tau_pct": roll_tau,
                        "train/episode_return": roll_ret,
                        **{f"ppo/{k}": v for k, v in stats.items()},
                    }
                )

            if update % 5 == 0 or update == start_update:
                elapsed = time.monotonic() - t_start
                print(
                    f"[upd {update:5d}/{num_updates}] step={global_step:9,d} | sps={sps:6.0f} | "
                    f"lvl={curriculum_level} | sr={100*roll_sr:5.1f}% | deg={roll_deg:5.1f} | "
                    f"tau={roll_tau:5.1f}% | ret={roll_ret:6.1f} | kl={stats['approx_kl']:.4f} | "
                    f"lr={stats['lr']:.1e} | {elapsed/60.0:5.1f}m",
                    flush=True,
                )

            if update % args.eval_interval == 0 or update == num_updates:
                vpath = (out_dir / "videos" / f"eval_step_{global_step:09d}.mp4") if args.record_video else None
                vpath_full = (
                    (out_dir / "videos" / f"eval_full_step_{global_step:09d}.mp4")
                    if args.record_video
                    else None
                )
                eval_cur = evaluate_policy(
                    model,
                    device,
                    curriculum_level=curriculum_level,
                    n_episodes=args.eval_episodes,
                    max_episode_steps=args.max_episode_steps,
                    video_path=vpath,
                )
                eval_full = evaluate_policy(
                    model,
                    device,
                    curriculum_level=len(CURRICULUM_STAGES) - 1,
                    n_episodes=args.eval_episodes,
                    max_episode_steps=args.max_episode_steps,
                    seed=19000,
                    video_path=vpath_full,
                )
                for k, v in eval_cur.items():
                    writer.add_scalar(f"eval_cur/{k}", v, global_step)
                for k, v in eval_full.items():
                    writer.add_scalar(f"eval_full_stage3/{k}", v, global_step)

                if wandb_run is not None:
                    import wandb  # type: ignore[import-not-found]

                    wlog: dict[str, Any] = {
                        "global_step": global_step,
                        **{f"eval_cur/{k}": v for k, v in eval_cur.items()},
                        **{f"eval_full_stage3/{k}": v for k, v in eval_full.items()},
                    }
                    if vpath is not None and vpath.exists():
                        wlog["video/eval_cur"] = wandb.Video(str(vpath), format="mp4")
                    if vpath_full is not None and vpath_full.exists():
                        wlog["video/eval_full_16_28N"] = wandb.Video(str(vpath_full), format="mp4")
                    wandb_run.log(wlog)

                print(
                    f"  [EVAL step={global_step:,}] cur(lvl {curriculum_level}): "
                    f"sr={100*eval_cur['success_rate']:5.1f}% deg={eval_cur['mean_max_deg']:5.1f} | "
                    f"full(16-28N): sr={100*eval_full['success_rate']:5.1f}% "
                    f"deg={eval_full['mean_max_deg']:5.1f} tau={eval_full['mean_peak_tau_pct']:5.1f}%",
                    flush=True,
                )

                save_checkpoint(
                    out_dir / "latest_policy.pt",
                    model,
                    optimizer,
                    global_step,
                    update,
                    curriculum_level,
                    best_score,
                    vars(args),
                )
                score = 100.0 * eval_full["success_rate"] + 0.5 * eval_full["mean_max_deg"] + 20.0 * curriculum_level
                if score >= best_score:
                    best_score = score
                    save_checkpoint(
                        out_dir / "best_policy.pt",
                        model,
                        optimizer,
                        global_step,
                        update,
                        curriculum_level,
                        best_score,
                        vars(args),
                    )
                    model.export_numpy_actor(out_dir / "actor_deploy.npz")

    finally:
        envs.close()
        writer.close()
        if wandb_run is not None:
            wandb_run.finish()


if __name__ == "__main__":
    main()
