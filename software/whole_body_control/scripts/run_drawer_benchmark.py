#!/usr/bin/env python3
"""Run and compare Whole-Body QP vs Decoupled Base-then-Arm on heavy drawer opening.

Records physical post-settle metrics, optional multi-view MP4 videos, and a
diagnostic time-series comparison plot.
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import imageio.v2 as imageio
import mujoco
import numpy as np

from maknae_wbc.config import WBCConfig, load_config
from maknae_wbc.controllers.decoupled_baseline import DecoupledBaselineController
from maknae_wbc.controllers.wbc_qp import WholeBodyQPController
from maknae_wbc.model.kinematics import WholeBodyKinematics
from maknae_wbc.sim.mujoco_backend import MuJoCoWholeBodyBackend
from maknae_wbc.sim.scene_builder import SceneOverrides
from maknae_wbc.tasks.drawer_opening import (
    DrawerEpisodeMetrics,
    DrawerOpeningSkill,
    DrawerPhase,
)


def run_rollout(
    cfg: WBCConfig,
    mode: str,
    overrides: SceneOverrides | None = None,
    max_sim_s: float = 18.0,
    video_path: Path | None = None,
    video_fps: int = 25,
) -> DrawerEpisodeMetrics:
    """Execute one full drawer-opening rollout and measure settled outcome."""
    backend = MuJoCoWholeBodyBackend(cfg, overrides=overrides)
    kin = WholeBodyKinematics(cfg.robot)
    if mode == "wbc":
        controller = WholeBodyQPController(cfg, kin)
        label = "Whole-Body QP"
    elif mode == "decoupled":
        controller = DecoupledBaselineController(cfg, kin)
        label = "Decoupled (Base-then-Arm)"
    else:
        raise ValueError(f"Unknown mode: {mode}")

    skill = DrawerOpeningSkill(cfg, kin, controller)
    state = backend.reset()
    skill.reset(state)

    dt = cfg.control.control_dt_s
    max_steps = int(round(max_sim_s / dt))
    render_stride = max(1, int(round((1.0 / dt) / video_fps)))

    frames: list[np.ndarray] = []
    renderer = (
        mujoco.Renderer(backend.model, height=480, width=640)
        if video_path is not None
        else None
    )
    vis_opt = mujoco.MjvOption()
    vis_opt.geomgroup[:] = False
    vis_opt.geomgroup[0] = True
    vis_opt.geomgroup[2] = True

    tau_lim = cfg.robot.arm_torque_limit_array()
    peak_arm_tau = np.zeros(5, dtype=np.float64)
    peak_wheel_tau = 0.0
    peak_contact = 0.0
    max_open = 0.0
    base_travel = 0.0
    prev_xy = state.base_pos_xy.copy()
    base_x_pull_start: float | None = None
    base_x_pull_end: float | None = None

    times: list[float] = []
    open_hist: list[float] = []
    bx_hist: list[float] = []
    bvx_hist: list[float] = []
    tau_ratio_hist: list[float] = []
    contact_hist: list[float] = []
    phase_hist: list[str] = []

    try:
        for step_idx in range(max_steps):
            handle = backend.get_handle_estimate()
            prev_phase = skill.phase
            cmd = skill.step(state, handle, dt_s=dt)
            if prev_phase != DrawerPhase.PULL_DRAWER and skill.phase == DrawerPhase.PULL_DRAWER:
                base_x_pull_start = float(state.base_pos_xy[0])
            if prev_phase == DrawerPhase.PULL_DRAWER and skill.phase != DrawerPhase.PULL_DRAWER:
                base_x_pull_end = float(state.base_pos_xy[0])

            state = backend.apply_command(cmd)
            open_m = backend.get_drawer_open_m()

            base_travel += float(np.linalg.norm(state.base_pos_xy - prev_xy))
            prev_xy = state.base_pos_xy.copy()
            peak_arm_tau = np.maximum(peak_arm_tau, np.abs(state.arm_torque_nm))
            peak_wheel_tau = max(peak_wheel_tau, float(np.max(np.abs(state.wheel_torque_nm))))
            peak_contact = max(peak_contact, float(state.gripper_contact_force_n))
            max_open = max(max_open, open_m)
            cur_tau_ratio = float(np.max(np.abs(state.arm_torque_nm) / np.maximum(tau_lim, 1e-6)))

            times.append(state.timestamp_s)
            open_hist.append(open_m)
            bx_hist.append(float(state.base_pos_xy[0]))
            bvx_hist.append(float(state.base_vel_vx))
            tau_ratio_hist.append(cur_tau_ratio)
            contact_hist.append(float(state.gripper_contact_force_n))
            phase_hist.append(skill.phase.value)

            if renderer is not None and step_idx % render_stride == 0:
                renderer.update_scene(backend.data, camera="iso_view", scene_option=vis_opt)
                iso = renderer.render().copy()
                renderer.update_scene(backend.data, camera="side_view", scene_option=vis_opt)
                side = renderer.render().copy()
                frames.append(np.concatenate([iso, side], axis=1))

            if skill.is_terminal:
                # Let physics settle for 0.5 s with base stopped before measuring final state
                for settle_i in range(int(round(0.5 / dt))):
                    state = backend.apply_command(cmd)
                    if renderer is not None and settle_i % render_stride == 0:
                        renderer.update_scene(backend.data, camera="iso_view", scene_option=vis_opt)
                        iso = renderer.render().copy()
                        renderer.update_scene(backend.data, camera="side_view", scene_option=vis_opt)
                        side = renderer.render().copy()
                        frames.append(np.concatenate([iso, side], axis=1))
                break
    finally:
        if renderer is not None:
            renderer.close()

    if video_path is not None and frames:
        video_path.parent.mkdir(parents=True, exist_ok=True)
        imageio.mimsave(str(video_path), frames, fps=video_fps)

    if base_x_pull_start is not None and base_x_pull_end is None:
        base_x_pull_end = float(state.base_pos_xy[0])
    pull_disp = (
        abs(base_x_pull_end - base_x_pull_start)
        if (base_x_pull_start is not None and base_x_pull_end is not None)
        else 0.0
    )

    final_open = backend.get_drawer_open_m()
    target_open = cfg.drawer_task.target_open_m
    # Physical post-settle success check
    success = (skill.phase == DrawerPhase.DONE) and (final_open >= target_open - 0.005)
    return DrawerEpisodeMetrics(
        controller_name=label,
        success=success,
        final_phase=skill.phase.value,
        failure_reason=skill.failure_reason,
        drawer_open_final_m=final_open,
        drawer_open_max_m=max_open,
        target_open_m=target_open,
        base_travel_m=base_travel,
        base_pull_displacement_m=pull_disp,
        peak_arm_torque_nm=peak_arm_tau,
        peak_arm_torque_ratio=float(np.max(peak_arm_tau / np.maximum(tau_lim, 1e-6))),
        peak_wheel_torque_nm=peak_wheel_tau,
        peak_contact_force_n=peak_contact,
        elapsed_sim_s=state.timestamp_s,
        times_s=times,
        drawer_open_hist_m=open_hist,
        base_x_hist_m=bx_hist,
        base_vx_hist_mps=bvx_hist,
        arm_torque_ratio_hist=tau_ratio_hist,
        contact_force_hist_n=contact_hist,
        phase_hist=phase_hist,
    )


def print_summary(results: list[DrawerEpisodeMetrics]) -> None:
    print("\n" + "=" * 86)
    print(f"{'Controller':26s} | {'Result':6s} | {'Open (m)':9s} | {'Pull dX':8s} | {'PeakArm%':8s} | {'PeakWhlNm':9s} | Note")
    print("-" * 86)
    for r in results:
        status = "PASS" if r.success else "FAIL"
        note = r.failure_reason if r.failure_reason else f"settled ({r.elapsed_sim_s:.1f}s)"
        print(
            f"{r.controller_name:26s} | {status:6s} | "
            f"{r.drawer_open_final_m:5.3f}/{r.target_open_m:.2f} | "
            f"{r.base_pull_displacement_m:6.3f} m | "
            f"{100.0 * r.peak_arm_torque_ratio:6.1f} % | "
            f"{r.peak_wheel_torque_nm:6.2f} Nm | {note}"
        )
    print("=" * 86)
    for r in results:
        print(f"  [{r.controller_name}] peak arm torques [Nm]: {np.round(r.peak_arm_torque_nm, 3)}  peak contact: {r.peak_contact_force_n:.1f} N")


def main() -> None:
    parser = argparse.ArgumentParser(description="Benchmark Whole-Body QP vs Decoupled drawer opening.")
    parser.add_argument("--friction", type=float, default=None, help="Drawer frictionloss [N]")
    parser.add_argument("--out-dir", type=Path, default=None, help="Optional directory for MP4 videos")
    parser.add_argument("--mode", choices=["both", "wbc", "decoupled"], default="both")
    args = parser.parse_args()

    cfg = load_config()
    ov = SceneOverrides(drawer_frictionloss_n=args.friction) if args.friction is not None else None
    modes = ["decoupled", "wbc"] if args.mode == "both" else [args.mode]

    results: list[DrawerEpisodeMetrics] = []
    for m in modes:
        vpath = (args.out_dir / f"drawer_{m}.mp4") if args.out_dir is not None else None
        res = run_rollout(cfg, mode=m, overrides=ov, video_path=vpath)
        results.append(res)
    print_summary(results)


if __name__ == "__main__":
    main()
