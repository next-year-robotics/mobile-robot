"""MuJoCo implementation of the RobotBackend protocol for Maknae."""
from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np

from maknae_wbc.config import WBCConfig
from maknae_wbc.interfaces.ros2_backend import twist_to_wheel_radps
from maknae_wbc.interfaces.types import HandleEstimate, WholeBodyCommand, WholeBodyState
from maknae_wbc.sim.scene_builder import (
    SceneOverrides,
    build_drawer_scene_model,
    reset_scene_to_home,
)


def quat_to_yaw(q: np.ndarray) -> float:
    """Extract planar yaw [rad] from MuJoCo scalar-first quaternion [w, x, y, z]."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class MuJoCoWholeBodyBackend:
    """Simulates Maknae (STM32 diff-drive + SO-101 arm) in MuJoCo at 500 Hz / 50 Hz."""

    def __init__(
        self,
        cfg: WBCConfig,
        overrides: SceneOverrides | None = None,
        robot_xml: str | Path | None = None,
        cabinet_xml: str | Path | None = None,
    ) -> None:
        self.cfg = cfg
        self.overrides = overrides or SceneOverrides()
        self.robot_xml = robot_xml
        self.cabinet_xml = cabinet_xml
        self.model, self.data = build_drawer_scene_model(
            cfg=cfg,
            overrides=self.overrides,
            robot_xml=robot_xml,
            cabinet_xml=cabinet_xml,
        )
        self._last_cmd: WholeBodyCommand | None = None

    def reset(
        self,
        overrides: SceneOverrides | None = None,
        rebuild: bool = False,
    ) -> WholeBodyState:
        if overrides is not None:
            self.overrides = overrides
            rebuild = True
        if rebuild:
            self.model, self.data = build_drawer_scene_model(
                cfg=self.cfg,
                overrides=self.overrides,
                robot_xml=self.robot_xml,
                cabinet_xml=self.cabinet_xml,
            )
        else:
            reset_scene_to_home(self.model, self.data, self.cfg, self.overrides)
        self._last_cmd = None
        return self.get_state()

    def get_state(self) -> WholeBodyState:
        d = self.data
        hw = self.cfg.robot

        base_qpos = d.joint("floating_base").qpos
        base_qvel = d.joint("floating_base").qvel
        base_xy = base_qpos[0:2].copy()
        base_yaw = quat_to_yaw(base_qpos[3:7])
        c, s = math.cos(base_yaw), math.sin(base_yaw)
        # Project world planar velocity onto base forward axis
        base_vx = float(c * base_qvel[0] + s * base_qvel[1])
        base_wz = float(base_qvel[5])

        wheel_pos = np.array(
            [
                float(d.joint("left_wheel_joint").qpos[0]),
                float(d.joint("right_wheel_joint").qpos[0]),
            ],
            dtype=np.float64,
        )
        wheel_vel = np.array(
            [
                float(d.joint("left_wheel_joint").qvel[0]),
                float(d.joint("right_wheel_joint").qvel[0]),
            ],
            dtype=np.float64,
        )
        wheel_tau = np.array(
            [
                float(d.actuator("left_wheel_velocity").force[0]),
                float(d.actuator("right_wheel_velocity").force[0]),
            ],
            dtype=np.float64,
        )

        arm_q = np.array(
            [float(d.joint(j).qpos[0]) for j in hw.arm_joints], dtype=np.float64
        )
        arm_dq = np.array(
            [float(d.joint(j).qvel[0]) for j in hw.arm_joints], dtype=np.float64
        )
        arm_tau = np.array(
            [float(d.actuator(f"{j}_position").force[0]) for j in hw.arm_joints],
            dtype=np.float64,
        )

        grip_q = float(d.joint(hw.gripper_joint).qpos[0])
        grip_dq = float(d.joint(hw.gripper_joint).qvel[0])
        grip_tau = float(d.actuator(f"{hw.gripper_joint}_position").force[0])

        imu_gyro = d.sensor("imu_gyro").data.copy()
        imu_acc = d.sensor("imu_accelerometer").data.copy()

        fix_c = d.sensor("fixed_jaw_drawer_contact").data
        mov_c = d.sensor("moving_jaw_drawer_contact").data
        # Each netforce sensor has layout [found, fx, fy, fz] (force in world frame)
        fix_f = fix_c[1:4].copy() if fix_c[0] > 0.5 else np.zeros(3, dtype=np.float64)
        mov_f = mov_c[1:4].copy() if mov_c[0] > 0.5 else np.zeros(3, dtype=np.float64)
        net_f = fix_f + mov_f
        contact_mag = float(np.linalg.norm(fix_f) + np.linalg.norm(mov_f))

        return WholeBodyState(
            timestamp_s=float(d.time),
            base_pos_xy=base_xy,
            base_yaw=base_yaw,
            base_vel_vx=base_vx,
            base_vel_wz=base_wz,
            wheel_pos_rad=wheel_pos,
            wheel_vel_radps=wheel_vel,
            wheel_torque_nm=wheel_tau,
            arm_q=arm_q,
            arm_dq=arm_dq,
            arm_torque_nm=arm_tau,
            gripper_q=grip_q,
            gripper_dq=grip_dq,
            gripper_torque_nm=grip_tau,
            imu_gyro_radps=imu_gyro,
            imu_acc_mps2=imu_acc,
            gripper_contact_force_n=contact_mag,
            gripper_contact_wrench_world=net_f,
        )

    def write_command_to_ctrl(self, cmd: WholeBodyCommand) -> None:
        """Write a WholeBodyCommand to MuJoCo actuators without stepping physics."""
        hw = self.cfg.robot
        vx = float(np.clip(cmd.base_vx_mps, -hw.max_base_vx_mps, hw.max_base_vx_mps))
        wz = float(np.clip(cmd.base_wz_radps, -hw.max_base_wz_radps, hw.max_base_wz_radps))
        w_left, w_right = twist_to_wheel_radps(
            vx,
            wz,
            hw.wheel_radius_m,
            hw.wheel_separation_m,
            hw.max_wheel_radps,
        )
        self.data.actuator("left_wheel_velocity").ctrl = w_left
        self.data.actuator("right_wheel_velocity").ctrl = w_right

        for jname, q_des in zip(hw.arm_joints, cmd.arm_q_target):
            jnt = self.model.joint(jname)
            lo, hi = float(jnt.range[0]), float(jnt.range[1])
            self.data.actuator(f"{jname}_position").ctrl = float(np.clip(q_des, lo, hi))

        gjnt = self.model.joint(hw.gripper_joint)
        glo, ghi = float(gjnt.range[0]), float(gjnt.range[1])
        self.data.actuator(f"{hw.gripper_joint}_position").ctrl = float(
            np.clip(cmd.gripper_q_target, glo, ghi)
        )
        self._last_cmd = cmd

    def apply_command(self, cmd: WholeBodyCommand) -> WholeBodyState:
        self.write_command_to_ctrl(cmd)
        n_sub = self.cfg.control.n_substeps
        for _ in range(n_sub):
            mujoco.mj_step(self.model, self.data)
        return self.get_state()

    def stop(self) -> None:
        st = self.get_state()
        self.write_command_to_ctrl(WholeBodyCommand.hold(st))

    def get_drawer_open_m(self) -> float:
        return float(self.data.joint("cab_drawer_slide").qpos[0])

    def get_drawer_vel_mps(self) -> float:
        return float(self.data.joint("cab_drawer_slide").qvel[0])

    def get_ee_pose(self) -> tuple[np.ndarray, np.ndarray]:
        site = self.data.site("grasp_site")
        return site.xpos.copy(), site.xmat.reshape(3, 3).copy()

    def get_handle_estimate(
        self,
        rng: np.random.Generator | None = None,
        pos_noise_std_m: float = 0.0,
    ) -> HandleEstimate:
        """Read handle site pose in world frame (with optional perception noise)."""
        site = self.data.site("cab_drawer_handle_grasp_site")
        pos = site.xpos.copy()
        rot = site.xmat.reshape(3, 3).copy()
        if rng is not None and pos_noise_std_m > 0.0:
            pos = pos + rng.normal(0.0, pos_noise_std_m, size=3)
        # In cabinet canonical frame, +X is pull direction and +Y is handle bar axis.
        # Site xmat transforms local axes to world frame.
        pull_dir = rot[:, 0].copy()
        pull_dir /= max(1e-9, float(np.linalg.norm(pull_dir)))
        bar_axis = rot[:, 1].copy()
        bar_axis /= max(1e-9, float(np.linalg.norm(bar_axis)))
        return HandleEstimate(
            pos_world=pos,
            pull_dir_world=pull_dir,
            bar_axis_world=bar_axis,
            drawer_open_m=self.get_drawer_open_m(),
        )
