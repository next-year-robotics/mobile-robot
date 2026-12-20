#!/usr/bin/env python3
"""Evaluate a trained Maknae Mini-Fridge policy (.pt or RPi5 .npz) and record MP4s."""
from __future__ import annotations

import argparse
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import imageio.v2 as imageio
import numpy as np
import torch

from maknae_wbc.envs.fridge_env import MaknaeFridgeEnv
from maknae_wbc.rl.ppo import AsymmetricActorCritic, NumpyActorPolicy
from maknae_wbc.sim.fridge_scene import FridgeSceneOverrides


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate trained Maknae Mini-Fridge RL policy")
    parser.add_argument("checkpoint", type=Path, help="Path to best_policy.pt or actor_deploy.npz")
    parser.add_argument("--episodes", type=int, default=10)
    parser.add_argument("--curriculum-level", type=int, default=3)
    parser.add_argument("--seal-force", type=float, default=None, help="Fix magnetic seal force [N]")
    parser.add_argument("--fridge-free", action="store_true", help="Test with free-standing rubber feet")
    parser.add_argument("--video-dir", type=Path, default=None, help="Save eval MP4 videos here")
    parser.add_argument("--seed", type=int, default=2026)
    args = parser.parse_args()

    if args.checkpoint.suffix == ".npz":
        np_policy = NumpyActorPolicy(args.checkpoint)
        act_fn = lambda obs: np_policy(obs)
    else:
        ckpt = torch.load(args.checkpoint, map_location="cpu", weights_only=False)
        model = AsymmetricActorCritic(
            actor_obs_dim=int(ckpt["actor_obs_dim"]),
            critic_obs_dim=int(ckpt["critic_obs_dim"]),
            act_dim=int(ckpt["act_dim"]),
            actor_hidden=tuple(ckpt.get("actor_hidden", (256, 256, 128))),
            critic_hidden=tuple(ckpt.get("critic_hidden", (256, 256, 128))),
        )
        model.load_state_dict(ckpt["model_state_dict"])
        model.eval()

        def act_fn(obs: np.ndarray) -> np.ndarray:
            with torch.no_grad():
                t = torch.as_tensor(obs, dtype=torch.float32).unsqueeze(0)
                return model.act_mean(t).squeeze(0).numpy()

    fixed_ov = (
        FridgeSceneOverrides(magnetic_seal_force_n=args.seal_force, fridge_free=args.fridge_free)
        if args.seal_force is not None
        else None
    )
    env = MaknaeFridgeEnv(
        curriculum_level=args.curriculum_level,
        fridge_free=args.fridge_free,
        render_mode="rgb_array" if args.video_dir is not None else None,
        fixed_overrides=fixed_ov,
    )

    successes, max_degs, peak_taus, seals = [], [], [], []
    try:
        for ep in range(args.episodes):
            obs, info0 = env.reset(seed=args.seed + ep)
            done = False
            frames = []
            step_i = 0
            info = info0
            while not done:
                act = act_fn(obs)
                obs, _, term, trunc, info = env.step(act)
                done = bool(term or trunc)
                if args.video_dir is not None and step_i % 2 == 0:
                    f = env.render()
                    if f is not None:
                        frames.append(f)
                step_i += 1
            ok = bool(info.get("is_success", False))
            successes.append(1.0 if ok else 0.0)
            max_degs.append(float(info.get("max_door_angle_deg", 0.0)))
            peak_taus.append(100.0 * float(info.get("peak_arm_torque_ratio", 0.0)))
            seals.append(float(info.get("seal_force_n", 0.0)))
            print(
                f"ep {ep:2d}: {'PASS' if ok else 'FAIL'} | seal={seals[-1]:4.1f}N | "
                f"max_door={max_degs[-1]:5.1f}deg | peak_arm={peak_taus[-1]:5.1f}%"
            )
            if args.video_dir is not None and frames:
                args.video_dir.mkdir(parents=True, exist_ok=True)
                imageio.mimsave(str(args.video_dir / f"eval_ep{ep:02d}.mp4"), frames, fps=15)
    finally:
        env.close()

    print("\n=== Sim2Real Evaluation Summary ===")
    print(f"Success Rate  : {100.0 * np.mean(successes):.1f}% ({int(sum(successes))}/{len(successes)})")
    print(f"Mean Max Angle: {np.mean(max_degs):.1f} deg (min={np.min(max_degs):.1f})")
    print(f"Mean Peak Arm : {np.mean(peak_taus):.1f}% of STS3215 limit")


if __name__ == "__main__":
    main()
