#!/usr/bin/env python3
"""Run 50-episode Sim2Real stress benchmark + Full-HD (1920x720) showcase rendering.

Evaluates trained Maknae Mini-Fridge WBC RL policies (best_policy.pt, latest_policy.pt,
actor_deploy.npz, and Arm-Only base-locked ablation) under both anchored and zero-shot
unanchored (fridge_free=True, 16.7 kg on rubber feet) physics, then renders crisp Full-HD
dual-camera showcase videos with real-time telemetry HUD.
"""
from __future__ import annotations

import argparse
import math
import os
import time
from pathlib import Path
from typing import Callable

os.environ.setdefault("MUJOCO_GL", "egl")

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import torch

from maknae_wbc.config import load_config
from maknae_wbc.envs.fridge_env import MaknaeFridgeEnv
from maknae_wbc.rl.ppo import AsymmetricActorCritic, NumpyActorPolicy
from maknae_wbc.sim.fridge_scene import FridgeSceneOverrides

FONT_KO = "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"
FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FONT_MONO = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf"


def _load_font(path: str, size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    try:
        return ImageFont.truetype(path, size)
    except OSError:
        return ImageFont.load_default()


def load_policy_as_numpy(ckpt_path: Path, cache_dir: Path) -> tuple[NumpyActorPolicy, dict]:
    ckpt = torch.load(ckpt_path, map_location="cpu", weights_only=False)
    model = AsymmetricActorCritic(
        actor_obs_dim=int(ckpt["actor_obs_dim"]),
        critic_obs_dim=int(ckpt["critic_obs_dim"]),
        act_dim=int(ckpt["act_dim"]),
        actor_hidden=tuple(ckpt.get("actor_hidden", (256, 256, 128))),
        critic_hidden=tuple(ckpt.get("critic_hidden", (256, 256, 128))),
    )
    model.load_state_dict(ckpt["model_state_dict"])
    model.eval()
    npz_out = cache_dir / f"{ckpt_path.stem}_actor.npz"
    model.export_numpy_actor(npz_out)
    meta = {
        "global_step": int(ckpt.get("global_step", 0)),
        "curriculum_level": int(ckpt.get("curriculum_level", 0)),
        "best_score": float(ckpt.get("best_score", 0.0)),
    }
    return NumpyActorPolicy(npz_out), meta


def benchmark_policy(
    label: str,
    act_fn: Callable[[np.ndarray], np.ndarray],
    episodes: int,
    fridge_free: bool,
    curriculum_level: int = 3,
    seed: int = 2026,
) -> dict[str, float]:
    cfg = load_config()
    arm_lim = cfg.robot.arm_torque_limit_array()
    env = MaknaeFridgeEnv(
        cfg=cfg,
        curriculum_level=curriculum_level,
        max_episode_steps=250,
        fridge_free=fridge_free,
        render_mode=None,
    )
    fridge_bid = int(mujoco.mj_name2id(env.backend.model, mujoco.mjtObj.mjOBJ_BODY, "fridge_mini_fridge"))

    successes: list[float] = []
    max_degs: list[float] = []
    times_s: list[float] = []
    chassis_fs: list[float] = []
    slides_mm: list[float] = []
    pull_taus: list[float] = []
    peak_taus: list[float] = []

    try:
        for ep in range(episodes):
            obs, _ = env.reset(seed=seed + ep)
            p0 = env.backend.data.xpos[fridge_bid].copy()
            ep_max_deg = 0.0
            ep_chassis = 0.0
            ep_slide = 0.0
            ep_pull_tau = 0.0
            ep_peak_tau = 0.0
            ok = False
            steps = 0
            for step in range(250):
                act = act_fn(obs)
                obs, _, term, trunc, info = env.step(act)
                steps = step + 1
                deg = float(info["door_angle_deg"])
                ep_max_deg = max(ep_max_deg, deg)
                ep_chassis = max(ep_chassis, float(info["chassis_impact_n"]))
                p = env.backend.data.xpos[fridge_bid]
                ep_slide = max(ep_slide, float(np.linalg.norm(p[:2] - p0[:2])) * 1000.0)
                assert env._state is not None
                tau_r = float(np.max(np.abs(env._state.arm_torque_nm) / np.maximum(arm_lim, 1e-6)))
                ep_peak_tau = max(ep_peak_tau, tau_r)
                if deg < 85.0:
                    ep_pull_tau = max(ep_pull_tau, tau_r)
                if term or trunc:
                    ok = bool(info["is_success"])
                    break
            successes.append(1.0 if ok else 0.0)
            max_degs.append(ep_max_deg)
            times_s.append(steps * 0.04)
            chassis_fs.append(ep_chassis)
            slides_mm.append(ep_slide)
            pull_taus.append(100.0 * ep_pull_tau)
            peak_taus.append(100.0 * ep_peak_tau)
    finally:
        env.close()

    res = {
        "sr_pct": 100.0 * float(np.mean(successes)),
        "pass_cnt": float(sum(successes)),
        "episodes": float(episodes),
        "mean_deg": float(np.mean(max_degs)),
        "min_deg": float(np.min(max_degs)),
        "mean_time_s": float(np.mean(times_s)),
        "max_chassis_n": float(np.max(chassis_fs)),
        "mean_slide_mm": float(np.mean(slides_mm)),
        "max_slide_mm": float(np.max(slides_mm)),
        "mean_pull_tau_pct": float(np.mean(pull_taus)),
        "mean_peak_tau_pct": float(np.mean(peak_taus)),
    }
    print(
        f"[{label:34s}] SR={res['sr_pct']:5.1f}% ({int(res['pass_cnt']):2d}/{episodes:2d}) | "
        f"deg={res['mean_deg']:5.1f} (min {res['min_deg']:4.1f}) | t={res['mean_time_s']:.2f}s | "
        f"chassis_max={res['max_chassis_n']:4.1f}N | slide={res['mean_slide_mm']:4.1f}mm (max {res['max_slide_mm']:4.1f}) | "
        f"pull_tau={res['mean_pull_tau_pct']:4.1f}% | peak_tau={res['mean_peak_tau_pct']:4.1f}%"
    )
    return res


def make_title_card(
    title: str,
    subtitle: str,
    tag: str,
    width: int = 1920,
    height: int = 720,
    accent: tuple[int, int, int] = (56, 189, 248),
) -> np.ndarray:
    img = Image.new("RGB", (width, height), (14, 18, 27))
    draw = ImageDraw.Draw(img)

    # Subtle top/bottom accent bars
    draw.rectangle([0, 0, width, 6], fill=accent)
    draw.rectangle([0, height - 6, width, height], fill=accent)

    f_tag = _load_font(FONT_MONO, 24)
    f_title = _load_font(FONT_KO, 54)
    f_sub = _load_font(FONT_KO, 30)

    # Tag pill
    tb = draw.textbbox((0, 0), tag, font=f_tag)
    tw, th = tb[2] - tb[0], tb[3] - tb[1]
    px = (width - tw) // 2
    py = height // 2 - 125
    draw.rounded_rectangle([px - 22, py - 10, px + tw + 22, py + th + 14], radius=16, fill=(28, 38, 56), outline=accent, width=2)
    draw.text((px, py), tag, font=f_tag, fill=accent)

    # Title centered
    tb2 = draw.textbbox((0, 0), title, font=f_title)
    draw.text(((width - (tb2[2] - tb2[0])) // 2, height // 2 - 42), title, font=f_title, fill=(245, 248, 255))

    # Subtitle centered
    tb3 = draw.textbbox((0, 0), subtitle, font=f_sub)
    draw.text(((width - (tb3[2] - tb3[0])) // 2, height // 2 + 48), subtitle, font=f_sub, fill=(165, 180, 200))

    return np.asarray(img)


def render_dual_frame(
    renderer: mujoco.Renderer,
    data: mujoco.MjData,
    opt: mujoco.MjvOption,
    cam_left: str = "iso_view",
    cam_right: str = "top_view",
) -> np.ndarray:
    renderer.update_scene(data, camera=cam_left, scene_option=opt)
    left = renderer.render().copy()
    renderer.update_scene(data, camera=cam_right, scene_option=opt)
    right = renderer.render().copy()
    return np.concatenate([left, right], axis=1)


def draw_hud(
    frame: np.ndarray,
    chapter_ko: str,
    detail_en: str,
    t_s: float,
    door_deg: float,
    seal_n: float,
    vx: float,
    wz: float,
    grip_f: float,
    chassis_f: float,
    slide_mm: float,
    tau_ratios: np.ndarray,
    status_badge: tuple[str, tuple[int, int, int]] | None = None,
) -> np.ndarray:
    img = Image.fromarray(frame).convert("RGBA")
    overlay = Image.new("RGBA", img.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)
    w, h = img.size

    f_title = _load_font(FONT_KO, 24)
    f_sub = _load_font(FONT_MONO, 18)
    f_lbl = _load_font(FONT_MONO, 16)
    f_badge = _load_font(FONT_BOLD, 26)

    # Center divider between Iso and Top views
    draw.line([(w // 2, 0), (w // 2, h)], fill=(15, 23, 42, 220), width=4)

    # Top translucent bar
    draw.rectangle([0, 0, w, 62], fill=(12, 17, 26, 210))
    draw.text((22, 10), chapter_ko, font=f_title, fill=(245, 248, 255, 255))
    draw.text((22, 39), detail_en, font=f_lbl, fill=(148, 163, 184, 255))

    # Camera view labels
    draw.rounded_rectangle([w // 2 - 148, 72, w // 2 - 12, 102], radius=8, fill=(15, 23, 42, 185))
    draw.text((w // 2 - 134, 78), "ISO VIEW", font=f_lbl, fill=(226, 232, 240, 255))
    draw.rounded_rectangle([w - 148, 72, w - 12, 102], radius=8, fill=(15, 23, 42, 185))
    draw.text((w - 134, 78), "TOP VIEW", font=f_lbl, fill=(226, 232, 240, 255))

    # Top-right live badge
    if status_badge is not None:
        b_text, b_col = status_badge
        bb = draw.textbbox((0, 0), b_text, font=f_badge)
        bw = bb[2] - bb[0]
        draw.rounded_rectangle([w - bw - 52, 11, w - 20, 51], radius=10, fill=(*b_col, 235))
        draw.text((w - bw - 36, 16), b_text, font=f_badge, fill=(255, 255, 255, 255))

    # Bottom translucent telemetry strip
    bar_y = h - 76
    draw.rectangle([0, bar_y, w, h], fill=(12, 17, 26, 218))

    # Left: Door Angle Progress Bar (0 -> 82 target -> 106 max)
    bx0, by0, bx1, by1 = 24, bar_y + 36, 460, bar_y + 60
    draw.text((24, bar_y + 10), f"DOOR: {door_deg:5.1f} deg (target 82) | t={t_s:4.2f}s", font=f_sub, fill=(241, 245, 249, 255))
    draw.rounded_rectangle([bx0, by0, bx1, by1], radius=6, fill=(30, 41, 59, 255))
    frac = min(max(door_deg / 106.0, 0.0), 1.0)
    fill_col = (34, 197, 94, 255) if door_deg >= 82.0 else (56, 189, 248, 255)
    if frac > 0.01:
        draw.rounded_rectangle([bx0, by0, int(bx0 + frac * (bx1 - bx0)), by1], radius=6, fill=fill_col)
    # 82 deg target tick
    tx = int(bx0 + (82.0 / 106.0) * (bx1 - bx0))
    draw.line([(tx, by0 - 4), (tx, by1 + 4)], fill=(250, 204, 21, 255), width=3)

    # Middle: Whole-Body Base + Forces
    draw.text(
        (540, bar_y + 12),
        f"BASE  vx={vx:+.2f} m/s   wz={wz:+.2f} rad/s   SEAL={seal_n:.0f} N",
        font=f_sub,
        fill=(226, 232, 240, 255),
    )
    chassis_col = (248, 113, 113, 255) if chassis_f > 5.0 else (74, 222, 128, 255)
    draw.text(
        (540, bar_y + 42),
        f"GRIP={grip_f:4.1f} N   CHASSIS IMPACT={chassis_f:4.1f} N   FRIDGE SLIDE={slide_mm:4.1f} mm",
        font=f_lbl,
        fill=chassis_col,
    )

    # Right: 5-Joint STS3215 Torque Mini-Bars
    draw.text((1310, bar_y + 10), "SO-101 STS3215 TORQUE LOAD (%)", font=f_lbl, fill=(203, 213, 225, 255))
    jnames = ("J1", "J2", "J3", "J4", "J5")
    for idx, (jn, tr) in enumerate(zip(jnames, tau_ratios)):
        jx = 1310 + idx * 116
        pct = min(max(float(tr), 0.0), 1.0)
        bar_c = (248, 113, 113, 255) if pct > 0.90 else ((250, 204, 21, 255) if pct > 0.72 else (56, 189, 248, 255))
        draw.text((jx, bar_y + 32), f"{jn}:{int(round(pct*100)):3d}%", font=f_lbl, fill=(226, 232, 240, 255))
        draw.rounded_rectangle([jx, bar_y + 53, jx + 102, bar_y + 64], radius=4, fill=(30, 41, 59, 255))
        if pct > 0.02:
            draw.rounded_rectangle([jx, bar_y + 53, int(jx + pct * 102), bar_y + 64], radius=4, fill=bar_c)

    out = Image.alpha_composite(img, overlay).convert("RGB")
    return np.asarray(out)


def record_hd_case(
    filename: str,
    chapter_ko: str,
    detail_en: str,
    act_fn: Callable[[np.ndarray], np.ndarray],
    ov: FridgeSceneOverrides,
    out_dir: Path,
    max_steps: int = 160,
    expected_fail: bool = False,
) -> tuple[list[np.ndarray], np.ndarray]:
    cfg = load_config()
    arm_lim = cfg.robot.arm_torque_limit_array()
    env = MaknaeFridgeEnv(
        cfg=cfg,
        curriculum_level=3,
        max_episode_steps=max_steps,
        fridge_free=ov.fridge_free,
        render_mode=None,
        fixed_overrides=ov,
    )
    obs, _ = env.reset(seed=0)
    fridge_bid = int(mujoco.mj_name2id(env.backend.model, mujoco.mjtObj.mjOBJ_BODY, "fridge_mini_fridge"))
    p0 = env.backend.data.xpos[fridge_bid].copy()

    renderer = mujoco.Renderer(env.backend.model, height=720, width=960)
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = False
    opt.geomgroup[0] = True
    opt.geomgroup[2] = True

    frames: list[np.ndarray] = []
    success = False
    max_deg = 0.0
    max_slide = 0.0

    try:
        for step in range(max_steps):
            act = act_fn(obs)
            obs, _, term, trunc, info = env.step(act)
            st = env._state
            assert st is not None
            deg = float(info["door_angle_deg"])
            max_deg = max(max_deg, deg)
            chassis_f = float(info["chassis_impact_n"])
            p = env.backend.data.xpos[fridge_bid]
            slide_mm = float(np.linalg.norm(p[:2] - p0[:2])) * 1000.0
            max_slide = max(max_slide, slide_mm)
            tau_r = np.abs(st.arm_torque_nm) / np.maximum(arm_lim, 1e-6)

            badge = None
            if term and info.get("is_success"):
                success = True
                badge = ("SUCCESS  OPEN > 82 deg", (22, 163, 74))
            elif expected_fail and step >= max_steps - 20:
                badge = ("STALLED  ARM-ONLY FAIL", (220, 38, 38))
            elif deg >= 5.0:
                badge = ("SEAL CRACKED -> ARC PULL", (2, 132, 199))
            else:
                badge = ("APPROACH & HOOK POCKET", (71, 85, 105))

            raw = render_dual_frame(renderer, env.backend.data, opt)
            hud_f = draw_hud(
                raw,
                chapter_ko=chapter_ko,
                detail_en=detail_en,
                t_s=(step + 1) * 0.04,
                door_deg=deg,
                seal_n=ov.magnetic_seal_force_n,
                vx=st.base_vel_vx,
                wz=st.base_vel_wz,
                grip_f=st.gripper_contact_force_n,
                chassis_f=chassis_f,
                slide_mm=slide_mm,
                tau_ratios=tau_r,
                status_badge=badge,
            )
            frames.append(hud_f)
            if term or trunc:
                for _ in range(25):  # 1.0 s hold on final frame
                    frames.append(hud_f)
                break
    finally:
        renderer.close()
        env.close()

    mp4_path = out_dir / filename
    imageio.mimsave(
        str(mp4_path),
        frames,
        fps=25,
        codec="libx264",
        quality=8,
        macro_block_size=1,
    )
    print(f"  Rendered {mp4_path.name} ({len(frames)} frames, max_deg={max_deg:.1f}, slide={max_slide:.1f}mm, ok={success})")
    return frames, frames[-1]


def record_side_by_side_evolution(
    policy_left: NumpyActorPolicy,
    policy_right: NumpyActorPolicy,
    ov: FridgeSceneOverrides,
    out_dir: Path,
) -> tuple[list[np.ndarray], np.ndarray]:
    """Compare Level 0 (262k steps) vs Final Policy side-by-side on identical 22 N fridge."""
    cfg = load_config()
    env_l = MaknaeFridgeEnv(cfg=cfg, curriculum_level=3, max_episode_steps=110, fridge_free=ov.fridge_free, fixed_overrides=ov)
    env_r = MaknaeFridgeEnv(cfg=cfg, curriculum_level=3, max_episode_steps=110, fridge_free=ov.fridge_free, fixed_overrides=ov)
    obs_l, _ = env_l.reset(seed=0)
    obs_r, _ = env_r.reset(seed=0)

    ren_l = mujoco.Renderer(env_l.backend.model, height=720, width=960)
    ren_r = mujoco.Renderer(env_r.backend.model, height=720, width=960)
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = False
    opt.geomgroup[0] = True
    opt.geomgroup[2] = True

    f_title = _load_font(FONT_KO, 26)
    f_mono = _load_font(FONT_MONO, 20)

    frames: list[np.ndarray] = []
    done_l = False
    done_r = False
    deg_l = 0.0
    deg_r = 0.0
    ok_l = False
    ok_r = False

    try:
        for step in range(110):
            if not done_l:
                obs_l, _, term_l, trunc_l, info_l = env_l.step(policy_left(obs_l))
                deg_l = float(info_l["door_angle_deg"])
                ok_l = ok_l or bool(info_l["is_success"])
                done_l = bool(term_l or trunc_l)
            if not done_r:
                obs_r, _, term_r, trunc_r, info_r = env_r.step(policy_right(obs_r))
                deg_r = float(info_r["door_angle_deg"])
                ok_r = ok_r or bool(info_r["is_success"])
                done_r = bool(term_r or trunc_r)

            ren_l.update_scene(env_l.backend.data, camera="iso_view", scene_option=opt)
            img_l = ren_l.render().copy()
            ren_r.update_scene(env_r.backend.data, camera="iso_view", scene_option=opt)
            img_r = ren_r.render().copy()
            pair = np.concatenate([img_l, img_r], axis=1)

            im = Image.fromarray(pair).convert("RGBA")
            ovl = Image.new("RGBA", im.size, (0, 0, 0, 0))
            d = ImageDraw.Draw(ovl)
            d.line([(960, 0), (960, 720)], fill=(15, 23, 42, 240), width=6)
            d.rectangle([0, 0, 1920, 64], fill=(12, 17, 26, 215))
            d.text((24, 16), "커리큘럼 초기: Level 0 (26만 스텝, 4-8N 학습)", font=f_title, fill=(251, 191, 36, 255))
            d.text((984, 16), "최종 정책: Level 3 완주 (16-28N + 풀 Sim2Real DR)", font=f_title, fill=(74, 222, 128, 255))

            d.rectangle([0, 658, 1920, 720], fill=(12, 17, 26, 215))
            col_l = (74, 222, 128, 255) if ok_l else (248, 113, 113, 255)
            col_r = (74, 222, 128, 255) if ok_r else (56, 189, 248, 255)
            d.text((24, 676), f"22 N Seal Test | door = {deg_l:5.1f} deg | {'SUCCESS' if ok_l else 'STALLED / IN PROGRESS'}", font=f_mono, fill=col_l)
            d.text((984, 676), f"22 N Seal Test | door = {deg_r:5.1f} deg | {'SUCCESS' if ok_r else 'OPENING...'}  (t={(step+1)*0.04:.2f}s)", font=f_mono, fill=col_r)

            comp = np.asarray(Image.alpha_composite(im, ovl).convert("RGB"))
            frames.append(comp)
            if done_l and done_r:
                for _ in range(25):
                    frames.append(comp)
                break
        if frames and not (done_l and done_r):
            for _ in range(20):
                frames.append(frames[-1])
    finally:
        ren_l.close()
        ren_r.close()
        env_l.close()
        env_r.close()

    mp4_path = out_dir / "05_curriculum_L0_vs_Final_22N.mp4"
    imageio.mimsave(str(mp4_path), frames, fps=25, codec="libx264", quality=8, macro_block_size=1)
    print(f"  Rendered {mp4_path.name} ({len(frames)} frames | L0={deg_l:.1f}deg ok={ok_l} vs Final={deg_r:.1f}deg ok={ok_r})")
    return frames, frames[-1]


def main() -> None:
    parser = argparse.ArgumentParser(description="Benchmark & render Full-HD showcase for Maknae Mini-Fridge RL")
    parser.add_argument(
        "--ckpt-dir",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "outputs" / "fridge_ppo",
    )
    parser.add_argument("--episodes", type=int, default=50)
    parser.add_argument("--skip-benchmark", action="store_true")
    args = parser.parse_args()

    out_dir = args.ckpt_dir / "videos" / "showcase_hd"
    out_dir.mkdir(parents=True, exist_ok=True)
    cache_dir = out_dir / "_actors"
    cache_dir.mkdir(exist_ok=True)

    t0 = time.monotonic()
    best_pol, best_meta = load_policy_as_numpy(args.ckpt_dir / "best_policy.pt", cache_dir)
    latest_pol, latest_meta = load_policy_as_numpy(args.ckpt_dir / "latest_policy.pt", cache_dir)
    lvl0_pol, _ = load_policy_as_numpy(args.ckpt_dir / "ckpt_level_0.pt", cache_dir)

    # 0) Pure-NumPy RPi5 inference latency benchmark
    dummy_obs = np.zeros(156, dtype=np.float32)
    t_inf0 = time.perf_counter()
    for _ in range(1000):
        _ = latest_pol(dummy_obs)
    inf_ms = (time.perf_counter() - t_inf0)  # ms per 1 call (1000 calls in sec -> *1000/1000)
    print(f"Pure-NumPy RPi5 actor inference latency: {inf_ms:.3f} ms/step (25 Hz budget = 40.0 ms)")

    if args.skip_benchmark:
        win_pol = latest_pol
        win_tag = f"Final 25M Policy (step {latest_meta['global_step']:,})"
        winner_npz = cache_dir / "latest_policy_actor.npz"
    else:
        # 1) 50-episode Sim2Real Stress Benchmark
        print(f"\n=== 1. Sim2Real Stress Benchmark ({args.episodes} episodes, Stage 3 DR: 16-28 N) ===")
        arm_only_fn = lambda obs: np.concatenate([np.zeros(2, dtype=np.float32), latest_pol(obs)[2:]])
        benchmark_policy("Arm-Only Ablation (vx=wz=0)", arm_only_fn, episodes=20, fridge_free=False)
        b_anc = benchmark_policy(f"best_policy ({best_meta['global_step']//1000}k) Anchored", best_pol, episodes=args.episodes, fridge_free=False)
        b_free = benchmark_policy(f"best_policy ({best_meta['global_step']//1000}k) FREE-STANDING", best_pol, episodes=args.episodes, fridge_free=True)
        l_anc = benchmark_policy(f"latest_policy ({latest_meta['global_step']//1000}k) Anchored", latest_pol, episodes=args.episodes, fridge_free=False)
        l_free = benchmark_policy(f"latest_policy ({latest_meta['global_step']//1000}k) FREE-STANDING", latest_pol, episodes=args.episodes, fridge_free=True)

        # Pick overall winner (higher free-standing + anchored SR, lowest chassis impact & slide)
        b_rank = (b_anc["sr_pct"] + b_free["sr_pct"], -b_free["max_chassis_n"], -b_free["mean_slide_mm"])
        l_rank = (l_anc["sr_pct"] + l_free["sr_pct"], -l_free["max_chassis_n"], -l_free["mean_slide_mm"])
        if l_rank >= b_rank:
            win_pol = latest_pol
            win_tag = f"Final 25M Policy (step {latest_meta['global_step']:,})"
            winner_npz = cache_dir / "latest_policy_actor.npz"
        else:
            win_pol = best_pol
            win_tag = f"Best 6.55M Policy (step {best_meta['global_step']:,})"
            winner_npz = cache_dir / "best_policy_actor.npz"
    print(f"\n>>> Selected Showcase Winner: {win_tag} ({winner_npz.name})")

    # 2) Full-HD (1920x720) Showcase Rendering
    print("\n=== 2. Rendering Full-HD (1920x720, 25fps) Showcase Videos ===")
    combined: list[np.ndarray] = []
    thumbnails: list[np.ndarray] = []

    def add_chapter(title: str, subtitle: str, tag: str, accent: tuple[int, int, int], frames: list[np.ndarray], thumb: np.ndarray) -> None:
        card = make_title_card(title, subtitle, tag, accent=accent)
        for _ in range(38):  # 1.5 s crisp chapter card
            combined.append(card)
        combined.extend(frames)
        thumbnails.append(thumb)

    # Intro card
    intro = make_title_card(
        "Maknae 전신 제어(WBC) 미니 냉장고 열기 RL",
        f"Asymmetric PPO on MuJoCo · 472x492x450 mm · Nonlinear Magnetic Gasket · {win_tag}",
        "NEXT YEAR ROBOTICS · SIM2REAL SHOWCASE",
        accent=(56, 189, 248),
    )
    for _ in range(50):  # 2.0 s intro
        combined.append(intro)

    # Scene 0: Arm-Only Ablation Fail
    ov_22 = FridgeSceneOverrides(
        magnetic_seal_force_n=22.0,
        hinge_frictionloss_nm=0.45,
        hinge_closing_bias_nm=0.15,
        fridge_free=False,
        robot_init_x_m=0.55,
        robot_init_y_m=0.10,
        robot_init_yaw_rad=0.0,
    )
    f0, th0 = record_hd_case(
        "00_ablation_arm_only_22N_FAIL.mp4",
        "비교 실험: 베이스 고정 (Arm-Only, 바퀴 잠금)",
        "22 N Magnetic Gasket | Base Locked (vx=0, wz=0) -> STS3215 Torque & Reach Limit",
        act_fn=lambda obs: np.concatenate([np.zeros(2, dtype=np.float32), win_pol(obs)[2:]]),
        ov=ov_22,
        out_dir=out_dir,
        max_steps=90,
        expected_fail=True,
    )
    add_chapter(
        "1. 베이스 고정 (Arm-Only) 실패 비교",
        "바퀴 없이 SO-101 팔만 쓰면 22 N 자석 패킹과 회전 반경을 넘지 못함",
        "ABLATION · WHY WHOLE-BODY CONTROL",
        (239, 68, 68),
        f0,
        th0,
    )

    # Scene 1: 22 N Nominal
    f1, th1 = record_hd_case(
        "01_wbc_rl_22N_nominal.mp4",
        "전신 제어 RL: 실물 규격 22 N 미니 냉장고 개방",
        "22 N Magnetic Gasket | Whole-Body Hook + Non-Holonomic Curved Arc Backing",
        act_fn=win_pol,
        ov=ov_22,
        out_dir=out_dir,
    )
    add_chapter(
        "2. 전신 제어 RL — 22 N 미니 냉장고 정면 개방",
        "윗포켓 걸기 → 바퀴 후진·선회로 자석 패킹 뜯기 → 힌지 원호 추종",
        "WHOLE-BODY RL · 22 N SEAL",
        (34, 197, 94),
        f1,
        th1,
    )

    # Scene 2: 28 N Extreme + Offset
    ov_28_off = FridgeSceneOverrides(
        magnetic_seal_force_n=28.0,
        hinge_frictionloss_nm=0.65,
        hinge_closing_bias_nm=0.25,
        fridge_free=False,
        robot_init_x_m=0.47,
        robot_init_y_m=-0.03,
        robot_init_yaw_rad=math.radians(9.0),
    )
    f2, th2 = record_hd_case(
        "02_wbc_rl_28N_extreme_offset.mp4",
        "전신 제어 RL: 28 N 극한 패킹 + 초기 정렬 오차",
        "28 N Extreme Seal | Initial Pose Offset (-8 cm, -13 cm, +9 deg)",
        act_fn=win_pol,
        ov=ov_28_off,
        out_dir=out_dir,
    )
    add_chapter(
        "3. 극한 스트레스 — 28 N 패킹 + 정렬 오차",
        "접근 위치·각도 오차와 강한 자석 패킹(28 N)을 보정하며 개방",
        "ROBUSTNESS · 28 N + POSE OFFSET",
        (56, 189, 248),
        f2,
        th2,
    )

    # Scene 3: Zero-Shot Unanchored Free-Standing 22 N
    ov_free_22 = FridgeSceneOverrides(
        magnetic_seal_force_n=22.0,
        hinge_frictionloss_nm=0.45,
        hinge_closing_bias_nm=0.15,
        fridge_free=True,
        robot_init_x_m=0.55,
        robot_init_y_m=0.10,
        robot_init_yaw_rad=0.0,
    )
    f3, th3 = record_hd_case(
        "03_wbc_rl_unanchored_free_22N.mp4",
        "제로샷 전이: 바닥 비고정(16.7 kg) 22 N 냉장고",
        "Zero-Shot Unanchored Fridge (6-DoF Free Body on Rubber Feet) | 22 N Seal",
        act_fn=win_pol,
        ov=ov_free_22,
        out_dir=out_dir,
    )
    add_chapter(
        "4. 제로샷 전이 — 바닥 비고정 16.7 kg 미니 냉장고",
        "학습 중 한 번도 보지 않은 비고정(6-DoF) 환경에서도 밀림 최소화 개방",
        "ZERO-SHOT TRANSFER · UNANCHORED FRIDGE",
        (168, 85, 247),
        f3,
        th3,
    )

    # Scene 4: Zero-Shot Unanchored 28 N
    ov_free_28 = FridgeSceneOverrides(
        magnetic_seal_force_n=28.0,
        hinge_frictionloss_nm=0.60,
        hinge_closing_bias_nm=0.20,
        fridge_free=True,
        robot_init_x_m=0.52,
        robot_init_y_m=0.15,
        robot_init_yaw_rad=math.radians(-7.0),
    )
    f4, th4 = record_hd_case(
        "04_wbc_rl_unanchored_free_28N.mp4",
        "극한 제로샷: 바닥 비고정(16.7 kg) + 28 N 패킹",
        "Zero-Shot Unanchored Fridge | 28 N Extreme Seal + Yaw Offset (-7 deg)",
        act_fn=win_pol,
        ov=ov_free_28,
        out_dir=out_dir,
    )
    add_chapter(
        "5. 극한 제로샷 — 바닥 비고정 + 28 N 패킹",
        "16.7 kg 냉장고가 미끄러질 수 있는 조건에서 최대 자력 28 N 돌파",
        "EXTREME ZERO-SHOT · FREE + 28 N",
        (236, 72, 153),
        f4,
        th4,
    )

    # Scene 5: Curriculum Evolution L0 vs Final
    f5, th5 = record_side_by_side_evolution(lvl0_pol, win_pol, ov_22, out_dir)
    add_chapter(
        "6. 커리큘럼 학습 진화 비교 (Level 0 vs 최종)",
        "동일한 22 N 냉장고에서 초기 26만 스텝 정책 vs 최종 전신 제어 정책",
        "CURRICULUM LEARNING EVOLUTION",
        (250, 204, 21),
        f5,
        th5,
    )

    # Save combined Full-HD showcase MP4
    combined_path = out_dir / "maknae_fridge_showcase_FULL_HD.mp4"
    imageio.mimsave(
        str(combined_path),
        combined,
        fps=25,
        codec="libx264",
        quality=8,
        macro_block_size=1,
    )

    # Save 3x2 summary contact sheet for quick visual inspection
    sheet = Image.new("RGB", (3 * 960, 2 * 360), (12, 17, 26))
    for i, th in enumerate(thumbnails[:6]):
        r, c = divmod(i, 3)
        sheet.paste(Image.fromarray(th).resize((960, 360)), (c * 960, r * 360))
    sheet_path = out_dir / "showcase_summary_sheet.png"
    sheet.save(sheet_path)

    elapsed = time.monotonic() - t0
    print(f"\nALL DONE in {elapsed:.1f}s!")
    print(f"Combined Full-HD showcase: {combined_path}")
    print(f"Summary contact sheet    : {sheet_path}")


if __name__ == "__main__":
    main()
