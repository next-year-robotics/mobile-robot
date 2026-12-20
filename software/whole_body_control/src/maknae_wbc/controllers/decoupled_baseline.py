"""Decoupled Base-then-Arm baseline controller for apples-to-apples ablation.

Replicates the legacy primitive Maknae workflow:
  1. Drive the mobile base alone until parked at an optimal standoff distance
     in front of the cabinet, then STOP the base completely (v=0, w=0).
  2. Attempt to grasp and pull the drawer using ONLY the 5-DOF SO-101 arm
     (same OSQP IK solver, same limits, same gripper — only lock_base=True).

On a heavy long-stroke drawer, this baseline exposes the two fundamental limits
of decoupled control: (a) STS3215 arm torque saturation under heavy pull friction
and (b) insufficient straight-line arm workspace reach.
"""
from __future__ import annotations

import math

import numpy as np

from maknae_wbc.config import WBCConfig
from maknae_wbc.controllers.wbc_qp import WBCDiagnostics, WholeBodyQPController, WholeBodyTarget
from maknae_wbc.interfaces.types import HandleEstimate, WholeBodyCommand, WholeBodyState
from maknae_wbc.model.kinematics import WholeBodyKinematics


class DecoupledBaselineController:
    """Two-stage Base-Park -> Arm-Only manipulation baseline."""

    def __init__(
        self,
        cfg: WBCConfig,
        kin: WholeBodyKinematics,
        park_standoff_m: float = 0.585,
    ) -> None:
        self.cfg = cfg
        self.kin = kin
        self.park_standoff_m = float(park_standoff_m)
        self._qp = WholeBodyQPController(cfg, kin)
        self._base_parked = False

    @property
    def base_parked(self) -> bool:
        return self._base_parked

    @property
    def last_diagnostics(self) -> WBCDiagnostics | None:
        return self._qp.last_diagnostics

    def reset(self, state: WholeBodyState) -> None:
        self._qp.reset(state)
        self._base_parked = False

    def park_base_step(
        self,
        state: WholeBodyState,
        handle: HandleEstimate,
    ) -> tuple[WholeBodyCommand, bool]:
        """Drive base to park_standoff_m in front of handle, holding arm at home."""
        hw = self.cfg.robot
        p_hat = handle.pull_dir_world[0:2]
        p_norm = float(np.linalg.norm(p_hat))
        p_hat = p_hat / max(1e-9, p_norm)

        # Target base position along pull_dir from handle, facing opposite pull_dir
        goal_xy = handle.pos_world[0:2] + self.park_standoff_m * p_hat
        goal_yaw = math.atan2(-p_hat[1], -p_hat[0])

        err_xy = goal_xy - state.base_pos_xy
        # Project onto forward and lateral axes of robot
        c, s = math.cos(state.base_yaw), math.sin(state.base_yaw)
        err_fwd = c * err_xy[0] + s * err_xy[1]
        err_lat = -s * err_xy[0] + c * err_xy[1]
        err_yaw = math.atan2(math.sin(goal_yaw - state.base_yaw), math.cos(goal_yaw - state.base_yaw))

        if abs(err_fwd) < 0.015 and abs(err_lat) < 0.025 and abs(err_yaw) < 0.04 and abs(state.base_vel_vx) < 0.02:
            self._base_parked = True
            self._qp.reset(state)
            return WholeBodyCommand(
                base_vx_mps=0.0,
                base_wz_radps=0.0,
                arm_q_target=np.asarray(hw.arm_home_q, dtype=np.float64),
                gripper_q_target=float(hw.gripper_open_q),
            ), True

        vx = float(np.clip(1.2 * err_fwd, -0.22, 0.22))
        wz = float(np.clip(2.0 * err_yaw + 1.8 * err_lat, -0.65, 0.65))
        return WholeBodyCommand(
            base_vx_mps=vx,
            base_wz_radps=wz,
            arm_q_target=np.asarray(hw.arm_home_q, dtype=np.float64),
            gripper_q_target=float(hw.gripper_open_q),
        ), False

    def compute(
        self,
        state: WholeBodyState,
        target: WholeBodyTarget,
    ) -> WholeBodyCommand:
        """Compute arm-only QP command with base strictly locked (v=0, w=0)."""
        # For arm-only manipulation, don't fight the arm with a fixed-reach brace pose
        locked_target = WholeBodyTarget(
            ee_pos_world=target.ee_pos_world,
            ee_rot_world=target.ee_rot_world,
            gripper_q_target=target.gripper_q_target,
            ee_vel_ff_world=target.ee_vel_ff_world,
            posture_q_ref=state.arm_q,
            mode="FREE_SPACE",
            pull_dir_world=target.pull_dir_world,
            lock_base=True,
            base_vx_bias=0.0,
        )
        return self._qp.compute(state, locked_target)
