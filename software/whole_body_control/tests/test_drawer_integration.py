"""End-to-end physics integration test: Whole-Body QP vs Decoupled on heavy drawer."""
from __future__ import annotations

import numpy as np

from maknae_wbc.config import load_config
from maknae_wbc.controllers.decoupled_baseline import DecoupledBaselineController
from maknae_wbc.controllers.wbc_qp import WholeBodyQPController
from maknae_wbc.model.kinematics import WholeBodyKinematics
from maknae_wbc.sim.mujoco_backend import MuJoCoWholeBodyBackend
from maknae_wbc.sim.scene_builder import SceneOverrides
from maknae_wbc.tasks.drawer_opening import DrawerOpeningSkill, DrawerPhase


def _run_episode(mode: str, friction_n: float = 16.0) -> tuple[bool, float, float, DrawerPhase]:
    cfg = load_config()
    ov = SceneOverrides(drawer_frictionloss_n=friction_n)
    backend = MuJoCoWholeBodyBackend(cfg, overrides=ov)
    kin = WholeBodyKinematics(cfg.robot)
    ctrl = (
        WholeBodyQPController(cfg, kin)
        if mode == "wbc"
        else DecoupledBaselineController(cfg, kin)
    )
    skill = DrawerOpeningSkill(cfg, kin, ctrl)
    state = backend.reset()
    skill.reset(state)

    tau_lim = cfg.robot.arm_torque_limit_array()
    peak_tau_ratio = 0.0
    dt = cfg.control.control_dt_s
    for _ in range(int(14.0 / dt)):
        handle = backend.get_handle_estimate()
        cmd = skill.step(state, handle, dt_s=dt)
        state = backend.apply_command(cmd)
        ratio = float(np.max(np.abs(state.arm_torque_nm) / np.maximum(tau_lim, 1e-6)))
        peak_tau_ratio = max(peak_tau_ratio, ratio)
        if skill.is_terminal:
            for _ in range(int(0.4 / dt)):
                state = backend.apply_command(cmd)
            break

    final_open = backend.get_drawer_open_m()
    success = (skill.phase == DrawerPhase.DONE) and (final_open >= cfg.drawer_task.target_open_m - 0.005)
    return success, final_open, peak_tau_ratio, skill.phase


def test_wbc_opens_heavy_drawer_while_decoupled_fails() -> None:
    dec_ok, dec_open, dec_tau, dec_phase = _run_episode("decoupled", friction_n=16.0)
    wbc_ok, wbc_open, wbc_tau, wbc_phase = _run_episode("wbc", friction_n=16.0)

    assert not dec_ok, f"Decoupled baseline unexpectedly succeeded ({dec_open:.3f} m)"
    assert dec_open < 0.24
    assert dec_tau >= 0.98  # hits STS3215 torque saturation

    assert wbc_ok, f"Whole-Body QP failed: phase={wbc_phase}, open={wbc_open:.3f} m"
    assert wbc_open >= 0.28
    assert wbc_tau < 0.80  # stays safely below STS3215 torque limit
