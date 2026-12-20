"""Whole-body kinematics, non-holonomic Jacobian, and gravity/wrench estimation.

Maintains a lightweight standalone MuJoCo kinematic mirror of Maknae so the exact
same FK, differential-drive + 5-DOF arm Jacobian, and gravity compensation run
identically inside simulation and on the real Raspberry Pi 5 without any scene
or simulator dependency.
"""
from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np

from maknae_wbc.config import RobotHardwareConfig
from maknae_wbc.sim.robot_spec import build_kinematics_only_model


def rotation_error_world(r_cur: np.ndarray, r_des: np.ndarray) -> np.ndarray:
    """Compute 3D orientation error vector in world frame rotating r_cur -> r_des.

    Uses exact SO(3) logarithm via unit quaternion axis-angle so large errors stay
    well-conditioned and sign-consistent.
    """
    r_err = r_des @ r_cur.T
    q = np.zeros(4, dtype=np.float64)
    mujoco.mju_mat2Quat(q, r_err.reshape(9))
    if q[0] < 0.0:
        q = -q
    vec = q[1:4]
    sin_half = float(np.linalg.norm(vec))
    if sin_half < 1e-9:
        return np.zeros(3, dtype=np.float64)
    angle = 2.0 * math.atan2(sin_half, float(np.clip(q[0], -1.0, 1.0)))
    return (angle / sin_half) * vec


class WholeBodyKinematics:
    """Exact non-holonomic mobile manipulator kinematics for Maknae (2 base + 5 arm = 7 DOF)."""

    def __init__(
        self,
        hw_cfg: RobotHardwareConfig,
        robot_xml: str | Path | None = None,
    ) -> None:
        self.hw_cfg = hw_cfg
        self.model = build_kinematics_only_model(hw_cfg=hw_cfg, robot_xml=robot_xml)
        self.data = mujoco.MjData(self.model)

        self._grasp_site_id = int(self.model.site("grasp_site").id)
        self._base_dof = int(self.model.joint("floating_base").dofadr[0])
        self._arm_dofs = np.array(
            [int(self.model.joint(j).dofadr[0]) for j in hw_cfg.arm_joints],
            dtype=np.int64,
        )
        self._arm_lower = np.array(
            [float(self.model.joint(j).range[0]) for j in hw_cfg.arm_joints],
            dtype=np.float64,
        )
        self._arm_upper = np.array(
            [float(self.model.joint(j).range[1]) for j in hw_cfg.arm_joints],
            dtype=np.float64,
        )
        self._base_yaw = 0.0
        self._jacp = np.zeros((3, self.model.nv), dtype=np.float64)
        self._jacr = np.zeros((3, self.model.nv), dtype=np.float64)

    @property
    def arm_lower_limits(self) -> np.ndarray:
        return self._arm_lower.copy()

    @property
    def arm_upper_limits(self) -> np.ndarray:
        return self._arm_upper.copy()

    def update(
        self,
        base_pos_xy: np.ndarray,
        base_yaw: float,
        arm_q: np.ndarray,
        gripper_q: float = 0.0,
    ) -> None:
        """Synchronize kinematic mirror with current robot proprioception."""
        self._base_yaw = float(base_yaw)
        d = self.data
        d.qvel[:] = 0.0
        d.qacc[:] = 0.0
        d.joint("floating_base").qpos[:] = [
            float(base_pos_xy[0]),
            float(base_pos_xy[1]),
            0.05,
            math.cos(0.5 * self._base_yaw),
            0.0,
            0.0,
            math.sin(0.5 * self._base_yaw),
        ]
        for jname, val in zip(self.hw_cfg.arm_joints, arm_q):
            d.joint(jname).qpos = float(val)
        d.joint(self.hw_cfg.gripper_joint).qpos = float(gripper_q)
        mujoco.mj_kinematics(self.model, d)
        mujoco.mj_comPos(self.model, d)

    def grasp_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """Return (pos_world (3,), rot_world (3, 3)) of grasp_site."""
        s = self.data.site("grasp_site")
        return s.xpos.copy(), s.xmat.reshape(3, 3).copy()

    def whole_body_jacobian(self) -> np.ndarray:
        """Compute exact 6x7 whole-body Jacobian mapping [v, wz, dq_arm(5)] -> [v_ee, w_ee].

        Respects the non-holonomic differential drive constraint:
          dx_world = cos(yaw) * v
          dy_world = sin(yaw) * v
          wz_body  = wz
        """
        mujoco.mj_jacSite(self.model, self.data, self._jacp, self._jacr, self._grasp_site_id)
        j_full = np.vstack([self._jacp, self._jacr])  # (6, nv)

        # Freejoint qvel ordering in MuJoCo: [vx_w, vy_w, vz_w, wx_b, wy_b, wz_b]
        b0 = self._base_dof
        j_base_planar = j_full[:, [b0 + 0, b0 + 1, b0 + 5]]  # (6, 3)
        c, s = math.cos(self._base_yaw), math.sin(self._base_yaw)
        g_nh = np.array(
            [
                [c, 0.0],
                [s, 0.0],
                [0.0, 1.0],
            ],
            dtype=np.float64,
        )
        j_base_nh = j_base_planar @ g_nh  # (6, 2)
        j_arm = j_full[:, self._arm_dofs]  # (6, 5)
        return np.hstack([j_base_nh, j_arm])  # (6, 7)

    def arm_jacobian(self) -> np.ndarray:
        """Return 6x5 arm-only Jacobian in world frame."""
        return self.whole_body_jacobian()[:, 2:7]

    def gravity_torques_arm(self) -> np.ndarray:
        """Compute static gravity compensation torques [Nm] on the 5 arm joints."""
        mujoco.mj_rne(self.model, self.data, 0, self.data.qfrc_bias)
        return self.data.qfrc_bias[self._arm_dofs].copy()

    def estimate_ee_force_world(self, arm_torque_nm: np.ndarray, damping: float = 0.03) -> np.ndarray:
        """Estimate external force applied BY environment ON end-effector from arm torques.

        Since tau_act = tau_gravity - J_lin^T * f_ext_on_ee, we have:
          J_lin^T * f_ext_on_ee = tau_gravity - tau_act
        Solved via damped pseudoinverse (works without a dedicated F/T sensor).
        """
        tau_g = self.gravity_torques_arm()
        tau_ext = tau_g - np.asarray(arm_torque_nm, dtype=np.float64)
        j_lin = self.arm_jacobian()[0:3, :]  # (3, 5)
        # Solve min || J_lin^T f - tau_ext ||^2 + damping^2 ||f||^2
        a = j_lin.T  # (5, 3)
        gram = a.T @ a + (damping * damping) * np.eye(3)
        return np.linalg.solve(gram, a.T @ tau_ext)
