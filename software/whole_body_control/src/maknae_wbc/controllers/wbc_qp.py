"""Velocity-resolved Quadratic Programming Whole-Body Controller for Maknae.

Solves a 7-DOF convex QP at every control tick (50 Hz) over the non-holonomic
generalized velocity vector u = [base_vx, base_wz, dq_arm(5)]:
  - Primary task:  SE(3) end-effector twist tracking (pos + rot + feedforward + admittance)
  - Secondary task: Mechanical-advantage bracing posture with torque-aware load transfer
  - Regularization: Effort & slew-rate smoothing
  - Hard constraints:
      * Arm joint position barriers (velocity damper) + velocity & acceleration bounds
      * Base linear/angular velocity & acceleration bounds
      * Coupled differential-drive wheel-speed polytope (|v +/- (L/2)*w| <= v_wheel_max)
      * Optional base lock (for fair decoupled baseline ablation)
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Literal

import numpy as np
import osqp
import scipy.sparse as sp

from maknae_wbc.config import WBCConfig
from maknae_wbc.interfaces.types import WholeBodyCommand, WholeBodyState
from maknae_wbc.model.kinematics import WholeBodyKinematics, rotation_error_world


@dataclass(frozen=True)
class WholeBodyTarget:
    """Task-space command consumed by WholeBodyQPController."""

    ee_pos_world: np.ndarray          # (3,) desired grasp_site position [m]
    ee_rot_world: np.ndarray          # (3, 3) desired grasp_site rotation matrix
    gripper_q_target: float           # desired gripper jaw angle [rad]
    ee_vel_ff_world: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    posture_q_ref: np.ndarray | None = None
    mode: Literal["FREE_SPACE", "HEAVY_PULL"] = "FREE_SPACE"
    pull_dir_world: np.ndarray | None = None
    lock_base: bool = False
    base_vx_bias: float = 0.0         # optional RL/task bias on base forward/back velocity


@dataclass(frozen=True)
class WBCDiagnostics:
    """Per-tick telemetry for logging, plotting, and Studio UI."""

    u_sol: np.ndarray                 # (7,) [v, wz, dq_arm(5)]
    ee_pos_err_m: float
    ee_rot_err_rad: float
    ee_force_est_world: np.ndarray    # (3,) torque-based EE force estimate
    max_arm_torque_ratio: float       # max |tau_i| / tau_lim_i
    qp_status: str


class WholeBodyQPController:
    """Real-time convex QP whole-body velocity controller (sim & real-robot identical)."""

    def __init__(self, cfg: WBCConfig, kin: WholeBodyKinematics) -> None:
        self.cfg = cfg
        self.kin = kin
        self.dt = float(cfg.control.control_dt_s)
        self._u_prev = np.zeros(7, dtype=np.float64)
        self._q_cmd_prev: np.ndarray | None = None
        self._last_diag: WBCDiagnostics | None = None

        # Pre-build constant constraint matrix A (9 x 7):
        # rows 0..6: identity box bounds on u
        # row 7: v - (L/2)*w  (left wheel linear speed)
        # row 8: v + (L/2)*w  (right wheel linear speed)
        half_l = 0.5 * cfg.robot.wheel_separation_m
        a_dense = np.zeros((9, 7), dtype=np.float64)
        a_dense[0:7, 0:7] = np.eye(7)
        a_dense[7, 0], a_dense[7, 1] = 1.0, -half_l
        a_dense[8, 0], a_dense[8, 1] = 1.0, +half_l
        self._A = sp.csc_matrix(a_dense)

    @property
    def last_diagnostics(self) -> WBCDiagnostics | None:
        return self._last_diag

    def reset(self, state: WholeBodyState) -> None:
        self._u_prev = np.zeros(7, dtype=np.float64)
        self._q_cmd_prev = state.arm_q.copy()
        self._last_diag = None

    def compute(
        self,
        state: WholeBodyState,
        target: WholeBodyTarget,
    ) -> WholeBodyCommand:
        hw = self.cfg.robot
        wc = self.cfg.control.wbc

        if self._q_cmd_prev is None:
            self._q_cmd_prev = state.arm_q.copy()

        # 1. Update kinematic mirror & compute exact 6x7 non-holonomic Jacobian
        self.kin.update(state.base_pos_xy, state.base_yaw, state.arm_q, state.gripper_q)
        ee_pos, ee_rot = self.kin.grasp_pose()
        j_wb = self.kin.whole_body_jacobian()  # (6, 7)

        # 2. Estimate EE external force from arm joint torques (sensor-free F/T proxy)
        f_ee_est = self.kin.estimate_ee_force_world(state.arm_torque_nm)

        # 3. Desired spatial twist [v_des, w_des]
        pos_err = target.ee_pos_world - ee_pos
        v_fb = wc.ee_pos_gain * pos_err
        v_norm = float(np.linalg.norm(v_fb))
        if v_norm > wc.max_ee_lin_vel_mps:
            v_fb = v_fb * (wc.max_ee_lin_vel_mps / v_norm)
        v_des = v_fb + target.ee_vel_ff_world

        # Gentle lateral/vertical admittance compliance during heavy pull so the
        # handle never binds on the prismatic rail if slight misalignment occurs.
        if (
            wc.admittance_enabled
            and target.mode == "HEAVY_PULL"
            and target.pull_dir_world is not None
        ):
            p_hat = target.pull_dir_world / max(1e-9, float(np.linalg.norm(target.pull_dir_world)))
            # Orthogonal component of estimated reaction force on EE
            f_orth = f_ee_est - float(np.dot(f_ee_est, p_hat)) * p_hat
            v_des[0] += wc.admittance_lat_gain * f_orth[0]
            v_des[1] += wc.admittance_lat_gain * f_orth[1]
            v_des[2] += wc.admittance_vert_gain * f_orth[2]

        rot_err = rotation_error_world(ee_rot, target.ee_rot_world)
        w_des = wc.ee_rot_gain * rot_err
        w_norm = float(np.linalg.norm(w_des))
        if w_norm > wc.max_ee_ang_vel_radps:
            w_des = w_des * (wc.max_ee_ang_vel_radps / w_norm)

        xi_des = np.concatenate([v_des, w_des])  # (6,)

        # 4. Mode- and load-adaptive task weights
        tau_limits = hw.arm_torque_limit_array()
        tau_ratios = np.abs(state.arm_torque_nm) / np.maximum(tau_limits, 1e-6)
        max_tau_ratio = float(np.max(tau_ratios))

        if target.mode == "HEAVY_PULL":
            w_base_reg = np.asarray(wc.pull_mode_base_reg, dtype=np.float64).copy()
            w_post = np.asarray(wc.pull_mode_posture_weight, dtype=np.float64).copy()
            q_ref = (
                target.posture_q_ref
                if target.posture_q_ref is not None
                else np.asarray(hw.arm_pull_brace_q, dtype=np.float64)
            )
        else:
            w_base_reg = np.asarray(wc.base_reg_weight, dtype=np.float64).copy()
            w_post = np.asarray(wc.posture_weight, dtype=np.float64).copy()
            q_ref = (
                target.posture_q_ref
                if target.posture_q_ref is not None
                else np.asarray(hw.arm_pull_brace_q, dtype=np.float64)
            )

        w_arm_reg = np.asarray(wc.arm_reg_weight, dtype=np.float64).copy()

        # Torque-aware base takeover: when arm joints approach STS3215 thermal/torque
        # limits, raise their regularization & bracing pull so the base absorbs the load.
        if not target.lock_base and max_tau_ratio > wc.torque_warn_ratio:
            excess = np.clip((tau_ratios - wc.torque_warn_ratio) / (1.0 - wc.torque_warn_ratio), 0.0, 1.5)
            w_arm_reg = w_arm_reg * (1.0 + wc.torque_boost_scale * excess)
            w_post = w_post * (1.0 + 0.5 * wc.torque_boost_scale * excess)
            w_base_reg[0] *= 0.5

        # Task-frame impedance weights:
        # In FREE_SPACE, track all 6-DOF tightly.
        # In HEAVY_PULL along a constrained prismatic rail, keep stiff tracking along
        # pull_dir while relaxing orthogonal vertical/lateral/pitch stiffness so chassis
        # pitch or millimeter rail offsets never induce internal fighting wrenches.
        if target.mode == "HEAVY_PULL" and target.pull_dir_world is not None:
            p_hat = target.pull_dir_world / max(1e-9, float(np.linalg.norm(target.pull_dir_world)))
            z_hat = np.array([0.0, 0.0, 1.0], dtype=np.float64)
            lat_hat = np.cross(z_hat, p_hat)
            lat_norm = float(np.linalg.norm(lat_hat))
            if lat_norm > 1e-6:
                lat_hat /= lat_norm
            else:
                lat_hat = np.array([0.0, 1.0, 0.0], dtype=np.float64)
            z_orth = np.cross(p_hat, lat_hat)
            r_task = np.column_stack([p_hat, lat_hat, z_orth])  # world <- task frame
            # Position: stiff along pull_dir (450), compliant lateral (25) & vertical (4)
            w_pos_task = np.diag([450.0, 25.0, 4.0])
            # Orientation: keep yaw/roll aligned, leave pitch around handle bar compliant
            w_rot_task = np.diag([15.0, 1.5, 25.0])
            w_ee = np.zeros((6, 6), dtype=np.float64)
            w_ee[0:3, 0:3] = r_task @ w_pos_task @ r_task.T
            w_ee[3:6, 3:6] = r_task @ w_rot_task @ r_task.T

            # Joint-space torque-relief admittance in HEAVY_PULL:
            # Relax non-gravity bending torques on pitch joints (shoulder_lift, elbow_flex,
            # wrist_flex) so the arm naturally aligns with the line of tension and sheds
            # internal rail-fighting wrenches, transferring load to the wheeled base.
            tau_g = self.kin.gravity_torques_arm()
            tau_excess = state.arm_torque_nm - tau_g
            dq_post = np.zeros(5, dtype=np.float64)
            # Keep shoulder_pan & wrist_roll centered on brace reference
            dq_post[0] = wc.posture_kp * (q_ref[0] - state.arm_q[0])
            dq_post[4] = wc.posture_kp * (q_ref[4] - state.arm_q[4])
            # On pitch joints: blend torque-relief compliance (-k_tau * tau_excess) with soft brace
            k_tau = 0.28  # rad/s per Nm of excess non-gravity torque
            for j_idx in (1, 2, 3):
                dq_post[j_idx] = -k_tau * float(tau_excess[j_idx]) + 0.45 * (q_ref[j_idx] - state.arm_q[j_idx])
        else:
            w_ee = np.diag(np.concatenate([wc.ee_pos_weight, wc.ee_rot_weight]))
            dq_post = wc.posture_kp * (q_ref - state.arm_q)

        # Assemble quadratic cost: 0.5 * u^T H u + g^T u
        H = 2.0 * (j_wb.T @ w_ee @ j_wb)
        g = -2.0 * (j_wb.T @ w_ee @ xi_des)

        # Posture task on arm velocities u[2:7]
        for i in range(5):
            idx = 2 + i
            H[idx, idx] += 2.0 * w_post[i]
            g[idx] += -2.0 * w_post[i] * dq_post[i]

        # Regularization (with optional base linear velocity bias for RL / heavy pull)
        w_reg = np.concatenate([w_base_reg, w_arm_reg])
        u_reg_ref = np.zeros(7, dtype=np.float64)
        u_reg_ref[0] = float(target.base_vx_bias)
        H += 2.0 * np.diag(w_reg)
        g += -2.0 * (w_reg * u_reg_ref)

        # Velocity smoothness (slew-rate quadratic penalty)
        w_smooth = np.concatenate([wc.smooth_weight_base, wc.smooth_weight_arm])
        H += 2.0 * np.diag(w_smooth)
        g += -2.0 * (w_smooth * self._u_prev)

        # Ensure strict symmetry and numerical SPD floor
        H = 0.5 * (H + H.T) + 1e-6 * np.eye(7)

        # 5. Assemble hard linear constraints l <= A u <= u_hi
        u_lo = np.zeros(7, dtype=np.float64)
        u_hi = np.zeros(7, dtype=np.float64)

        if target.lock_base:
            u_lo[0:2] = 0.0
            u_hi[0:2] = 0.0
        else:
            dv = hw.max_base_ax_mps2 * self.dt
            dw = hw.max_base_awz_radps2 * self.dt
            u_lo[0] = max(-hw.max_base_vx_mps, self._u_prev[0] - dv)
            u_hi[0] = min(+hw.max_base_vx_mps, self._u_prev[0] + dv)
            u_lo[1] = max(-hw.max_base_wz_radps, self._u_prev[1] - dw)
            u_hi[1] = min(+hw.max_base_wz_radps, self._u_prev[1] + dw)

        q_lower = self.kin.arm_lower_limits + hw.arm_limit_margin_rad
        q_upper = self.kin.arm_upper_limits - hw.arm_limit_margin_rad
        arm_vmax = hw.arm_max_vel_array()
        arm_amax = hw.arm_max_acc_array()
        barrier_tau = 4.0 * self.dt  # smooth 80 ms velocity-damper lookahead

        for i in range(5):
            idx = 2 + i
            dq_bar_lo = float(np.clip((q_lower[i] - state.arm_q[i]) / barrier_tau, -arm_vmax[i], arm_vmax[i]))
            dq_bar_hi = float(np.clip((q_upper[i] - state.arm_q[i]) / barrier_tau, -arm_vmax[i], arm_vmax[i]))
            dq_acc_lo = self._u_prev[idx] - arm_amax[i] * self.dt
            dq_acc_hi = self._u_prev[idx] + arm_amax[i] * self.dt
            lo_i = max(-arm_vmax[i], dq_acc_lo, dq_bar_lo)
            hi_i = min(+arm_vmax[i], dq_acc_hi, dq_bar_hi)
            if lo_i > hi_i:
                mid = float(np.clip(0.5 * (dq_bar_lo + dq_bar_hi), -arm_vmax[i], arm_vmax[i]))
                lo_i, hi_i = mid, mid
            u_lo[idx] = lo_i
            u_hi[idx] = hi_i

        v_whl = hw.max_wheel_speed_mps
        l_vec = np.concatenate([u_lo, [-v_whl, -v_whl]])
        u_vec = np.concatenate([u_hi, [+v_whl, +v_whl]])

        # 6. Solve small 7-var QP with OSQP
        P = sp.csc_matrix(np.triu(H))
        solver = osqp.OSQP()
        solver.setup(
            P=P,
            q=g,
            A=self._A,
            l=l_vec,
            u=u_vec,
            verbose=False,
            eps_abs=1e-7,
            eps_rel=1e-7,
            max_iter=400,
            polishing=False,
        )
        solver.warm_start(x=self._u_prev)
        res = solver.solve(raise_error=False)

        if res.info.status_val in (1, 2) and res.x is not None and np.all(np.isfinite(res.x)):
            u_star = np.asarray(res.x, dtype=np.float64)
            qp_status = str(res.info.status)
        else:
            u_star = np.zeros(7, dtype=np.float64)
            qp_status = f"fallback:{res.info.status}"

        self._u_prev = u_star.copy()

        # 7. Integrate arm joint velocity -> bounded-lead position target (STS3215-safe)
        q_next = self._q_cmd_prev + u_star[2:7] * self.dt
        lead = wc.max_pos_cmd_lead_rad
        q_next = np.clip(q_next, state.arm_q - lead, state.arm_q + lead)
        q_next = np.clip(q_next, self.kin.arm_lower_limits, self.kin.arm_upper_limits)
        self._q_cmd_prev = q_next.copy()

        self._last_diag = WBCDiagnostics(
            u_sol=u_star.copy(),
            ee_pos_err_m=float(np.linalg.norm(pos_err)),
            ee_rot_err_rad=float(np.linalg.norm(rot_err)),
            ee_force_est_world=f_ee_est,
            max_arm_torque_ratio=max_tau_ratio,
            qp_status=qp_status,
        )

        return WholeBodyCommand(
            base_vx_mps=float(u_star[0]),
            base_wz_radps=float(u_star[1]),
            arm_q_target=q_next,
            gripper_q_target=float(target.gripper_q_target),
        )
