"""Whole-body drawer opening task FSM (works with both WBC and Decoupled baseline).

Phases:
  0. PARK_BASE     (Decoupled baseline only: drive base to standoff & stop)
  1. PRE_GRASP     Align open gripper 9 cm in front of handle bar along pull axis
  2. INSERT_HANDLE Slide jaws smoothly around horizontal handle bar
  3. CLOSE_GRIPPER Close moving jaw onto bar and verify contact/stall
  4. PULL_DRAWER   Coordinate base reverse + arm bracing along drawer slide rail
  5. RELEASE       Stop base and open gripper jaws cleanly
  6. RETRACT       Back gripper clear of handle and settle before measuring success
  7. DONE / FAILED Terminal state with physical post-settle metrics
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from maknae_wbc.config import WBCConfig
from maknae_wbc.controllers.decoupled_baseline import DecoupledBaselineController
from maknae_wbc.controllers.wbc_qp import WholeBodyQPController, WholeBodyTarget
from maknae_wbc.interfaces.types import HandleEstimate, WholeBodyCommand, WholeBodyState
from maknae_wbc.model.kinematics import WholeBodyKinematics


class DrawerPhase(str, Enum):
    PARK_BASE = "PARK_BASE"
    PRE_GRASP = "PRE_GRASP"
    INSERT_HANDLE = "INSERT_HANDLE"
    CLOSE_GRIPPER = "CLOSE_GRIPPER"
    PULL_DRAWER = "PULL_DRAWER"
    RELEASE = "RELEASE"
    RETRACT = "RETRACT"
    DONE = "DONE"
    FAILED = "FAILED"


def desired_grasp_rotation(handle: HandleEstimate) -> np.ndarray:
    """Build world-frame rotation matrix for grasp_site aligned with a horizontal handle.

    grasp_site axes: +X forward into drawer (-pull_dir), +Z jaw opening (+world Z),
    +Y left along bar (Z x X).
    """
    x_axis = -handle.pull_dir_world.copy()
    x_axis[2] = 0.0
    x_norm = float(np.linalg.norm(x_axis))
    x_axis = x_axis / max(1e-9, x_norm)

    z_axis = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    y_axis = np.cross(z_axis, x_axis)
    y_axis /= max(1e-9, float(np.linalg.norm(y_axis)))
    z_axis = np.cross(x_axis, y_axis)
    return np.column_stack([x_axis, y_axis, z_axis])


@dataclass
class DrawerEpisodeMetrics:
    """Physical post-settle evaluation metrics for a drawer-opening rollout."""

    controller_name: str
    success: bool
    final_phase: str
    failure_reason: str
    drawer_open_final_m: float
    drawer_open_max_m: float
    target_open_m: float
    base_travel_m: float
    base_pull_displacement_m: float
    peak_arm_torque_nm: np.ndarray
    peak_arm_torque_ratio: float
    peak_wheel_torque_nm: float
    peak_contact_force_n: float
    elapsed_sim_s: float
    # Time-series traces for plotting & inspection
    times_s: list[float] = field(default_factory=list)
    drawer_open_hist_m: list[float] = field(default_factory=list)
    base_x_hist_m: list[float] = field(default_factory=list)
    base_vx_hist_mps: list[float] = field(default_factory=list)
    arm_torque_ratio_hist: list[float] = field(default_factory=list)
    contact_force_hist_n: list[float] = field(default_factory=list)
    phase_hist: list[str] = field(default_factory=list)


class DrawerOpeningSkill:
    """Hardware-agnostic task state machine driving a WBC or Decoupled controller."""

    def __init__(
        self,
        cfg: WBCConfig,
        kin: WholeBodyKinematics,
        controller: WholeBodyQPController | DecoupledBaselineController,
        target_open_m: float | None = None,
        pull_speed_mps: float = 0.11,
        max_pull_duration_s: float = 8.0,
    ) -> None:
        self.cfg = cfg
        self.kin = kin
        self.controller = controller
        self.is_decoupled = isinstance(controller, DecoupledBaselineController)
        self.target_open_m = (
            float(target_open_m) if target_open_m is not None else float(cfg.drawer_task.target_open_m)
        )
        self.pull_speed_mps = float(pull_speed_mps)
        self.max_pull_duration_s = float(max_pull_duration_s)

        self.phase = DrawerPhase.PARK_BASE if self.is_decoupled else DrawerPhase.PRE_GRASP
        self.phase_elapsed_s = 0.0
        self.failure_reason = ""
        self._pull_origin_world: np.ndarray | None = None
        self._pull_dir_world: np.ndarray | None = None
        self._grasp_rot_world: np.ndarray | None = None
        self._retract_target_world: np.ndarray | None = None
        self._pull_stall_timer_s = 0.0
        self._best_open_m = 0.0
        self._base_x_at_pull_start: float | None = None

    def reset(self, state: WholeBodyState) -> None:
        self.controller.reset(state)
        self.phase = DrawerPhase.PARK_BASE if self.is_decoupled else DrawerPhase.PRE_GRASP
        self.phase_elapsed_s = 0.0
        self.failure_reason = ""
        self._pull_origin_world = None
        self._pull_dir_world = None
        self._grasp_rot_world = None
        self._retract_target_world = None
        self._pull_stall_timer_s = 0.0
        self._best_open_m = 0.0
        self._base_x_at_pull_start = None

    @property
    def is_terminal(self) -> bool:
        return self.phase in (DrawerPhase.DONE, DrawerPhase.FAILED)

    def _enter(self, new_phase: DrawerPhase, reason: str = "") -> None:
        self.phase = new_phase
        self.phase_elapsed_s = 0.0
        if reason:
            self.failure_reason = reason

    def step(
        self,
        state: WholeBodyState,
        handle: HandleEstimate,
        dt_s: float | None = None,
    ) -> WholeBodyCommand:
        dt = float(dt_s) if dt_s is not None else float(self.cfg.control.control_dt_s)
        hw = self.cfg.robot
        self.phase_elapsed_s += dt

        self.kin.update(state.base_pos_xy, state.base_yaw, state.arm_q, state.gripper_q)
        ee_pos, _ = self.kin.grasp_pose()

        rot_des = desired_grasp_rotation(handle)
        p_hat = handle.pull_dir_world / max(1e-9, float(np.linalg.norm(handle.pull_dir_world)))
        brace_q = np.asarray(hw.arm_pull_brace_q, dtype=np.float64)

        if self.phase == DrawerPhase.PARK_BASE:
            assert isinstance(self.controller, DecoupledBaselineController)
            cmd, arrived = self.controller.park_base_step(state, handle)
            if arrived:
                self._enter(DrawerPhase.PRE_GRASP)
            elif self.phase_elapsed_s > 8.0:
                self._enter(DrawerPhase.FAILED, "base_park_timeout")
            return cmd

        if self.phase == DrawerPhase.PRE_GRASP:
            pre_pos = handle.pos_world + 0.095 * p_hat + np.array([0.0, 0.0, 0.002])
            target = WholeBodyTarget(
                ee_pos_world=pre_pos,
                ee_rot_world=rot_des,
                gripper_q_target=hw.gripper_open_q,
                posture_q_ref=brace_q,
                mode="FREE_SPACE",
            )
            cmd = self.controller.compute(state, target)
            pos_err = float(np.linalg.norm(pre_pos - ee_pos))
            if pos_err < 0.015 and abs(state.base_vel_vx) < 0.04:
                self._enter(DrawerPhase.INSERT_HANDLE)
            elif self.phase_elapsed_s > 8.0:
                self._enter(DrawerPhase.FAILED, f"pre_grasp_timeout(err={pos_err:.3f}m)")
            return cmd

        if self.phase == DrawerPhase.INSERT_HANDLE:
            # Place grasp_site right at handle bar center (with -1mm z so bar sits cleanly above fixed jaw)
            ins_pos = handle.pos_world + np.array([0.0, 0.0, -0.001])
            target = WholeBodyTarget(
                ee_pos_world=ins_pos,
                ee_rot_world=rot_des,
                gripper_q_target=hw.gripper_open_q,
                posture_q_ref=brace_q,
                mode="FREE_SPACE",
            )
            cmd = self.controller.compute(state, target)
            pos_err = float(np.linalg.norm(ins_pos - ee_pos))
            if pos_err < 0.012 and self.phase_elapsed_s > 0.35:
                self._pull_origin_world = handle.pos_world.copy()
                self._pull_dir_world = p_hat.copy()
                self._grasp_rot_world = rot_des.copy()
                self._enter(DrawerPhase.CLOSE_GRIPPER)
            elif self.phase_elapsed_s > 4.5:
                self._enter(DrawerPhase.FAILED, f"insert_timeout(err={pos_err:.3f}m)")
            return cmd

        if self.phase == DrawerPhase.CLOSE_GRIPPER:
            assert self._pull_origin_world is not None and self._grasp_rot_world is not None
            hold_pos = handle.pos_world + np.array([0.0, 0.0, -0.001])
            target = WholeBodyTarget(
                ee_pos_world=hold_pos,
                ee_rot_world=self._grasp_rot_world,
                gripper_q_target=hw.gripper_close_q,
                posture_q_ref=brace_q,
                mode="FREE_SPACE",
                lock_base=True,  # keep base rock-steady while jaw clamps onto bar
            )
            cmd = self.controller.compute(state, target)
            if self.phase_elapsed_s >= 0.65:
                # Verify gripper closed around bar (contact force or jaw stall)
                if state.gripper_contact_force_n > 0.5 or state.gripper_q > -0.05:
                    self._best_open_m = handle.drawer_open_m
                    self._pull_stall_timer_s = 0.0
                    self._base_x_at_pull_start = float(state.base_pos_xy[0])
                    self._enter(DrawerPhase.PULL_DRAWER)
                else:
                    self._enter(DrawerPhase.FAILED, "grasp_missed_handle")
            return cmd

        if self.phase == DrawerPhase.PULL_DRAWER:
            assert (
                self._pull_origin_world is not None
                and self._pull_dir_world is not None
                and self._grasp_rot_world is not None
            )
            # Closed-loop reactive pull reference along the drawer slide rail
            current_proj = float(np.dot(handle.pos_world - self._pull_origin_world, self._pull_dir_world))
            desired_proj = min(current_proj + 0.055, self.target_open_m + 0.025)
            pull_pos = self._pull_origin_world + desired_proj * self._pull_dir_world
            pull_pos[2] = self._pull_origin_world[2] - 0.001
            ff_vel = self.pull_speed_mps * self._pull_dir_world

            # Subtle base reverse bias during heavy pull encourages smooth base lead
            base_bias = 0.0 if self.is_decoupled else -self.pull_speed_mps
            target = WholeBodyTarget(
                ee_pos_world=pull_pos,
                ee_rot_world=self._grasp_rot_world,
                gripper_q_target=hw.gripper_close_q,
                ee_vel_ff_world=ff_vel,
                posture_q_ref=brace_q,
                mode="HEAVY_PULL",
                pull_dir_world=self._pull_dir_world,
                base_vx_bias=base_bias,
            )
            cmd = self.controller.compute(state, target)

            # Track opening progress and detect stall / handle slip
            if handle.drawer_open_m > self._best_open_m + 0.003:
                self._best_open_m = handle.drawer_open_m
                self._pull_stall_timer_s = 0.0
            else:
                self._pull_stall_timer_s += dt

            handle_dist = float(np.linalg.norm(ee_pos - handle.pos_world))
            if handle.drawer_open_m >= self.target_open_m:
                self._enter(DrawerPhase.RELEASE)
            elif handle_dist > 0.075:
                self._enter(
                    DrawerPhase.FAILED,
                    f"handle_slipped(open={handle.drawer_open_m:.3f}m, dist={handle_dist:.3f}m)",
                )
            elif self._pull_stall_timer_s > 2.2:
                self._enter(
                    DrawerPhase.FAILED,
                    f"pull_stalled(open={handle.drawer_open_m:.3f}m < target={self.target_open_m:.3f}m)",
                )
            elif self.phase_elapsed_s > self.max_pull_duration_s:
                self._enter(
                    DrawerPhase.FAILED,
                    f"pull_timeout(open={handle.drawer_open_m:.3f}m)",
                )
            return cmd

        if self.phase == DrawerPhase.RELEASE:
            # Stop base smoothly, hold measured arm posture without fighting the rail,
            # and open the moving jaw cleanly.
            cmd = WholeBodyCommand(
                base_vx_mps=0.0,
                base_wz_radps=0.0,
                arm_q_target=state.arm_q.copy(),
                gripper_q_target=float(hw.gripper_open_q),
            )
            if self.phase_elapsed_s >= 0.45:
                assert self._pull_dir_world is not None
                # Sync QP state to released posture and retract straight back & slightly down
                # so the fixed lower jaw slides clear below the horizontal bar with zero contact.
                self.controller.reset(state)
                self._retract_target_world = (
                    handle.pos_world
                    + 0.13 * self._pull_dir_world
                    + np.array([0.0, 0.0, -0.008])
                )
                self._enter(DrawerPhase.RETRACT)
            return cmd

        if self.phase == DrawerPhase.RETRACT:
            assert self._retract_target_world is not None and self._grasp_rot_world is not None
            target = WholeBodyTarget(
                ee_pos_world=self._retract_target_world,
                ee_rot_world=self._grasp_rot_world,
                gripper_q_target=hw.gripper_open_q,
                posture_q_ref=np.asarray(hw.arm_home_q, dtype=np.float64),
                mode="FREE_SPACE",
            )
            cmd = self.controller.compute(state, target)
            dist = float(np.linalg.norm(self._retract_target_world - ee_pos))
            # Allow clean retract + post-release physical settle before declaring DONE
            if (dist < 0.03 and self.phase_elapsed_s >= 0.8) or self.phase_elapsed_s >= 1.6:
                self._enter(DrawerPhase.DONE)
            return cmd

        # Terminal states (DONE / FAILED): stop base and hold safe arm posture
        return WholeBodyCommand.hold(state)
