"""Hardware-agnostic robot state, command, and backend interfaces.

Both MuJoCo simulation and real Maknae hardware (STM32 diff-drive /cmd_vel +
Feetech STS3215 SO-101 arm) implement RobotBackend so whole-body controllers
and RL policies transfer without rewriting control logic.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol, runtime_checkable

import numpy as np


@dataclass(frozen=True)
class WholeBodyState:
    """Snapshot of the mobile manipulator state at a control tick."""

    timestamp_s: float
    # Planar odometry / base pose in world (odom/map) frame
    base_pos_xy: np.ndarray        # (2,) [x, y] m
    base_yaw: float                # rad
    base_vel_vx: float             # m/s in base forward frame
    base_vel_wz: float             # rad/s yaw rate
    # Wheel states
    wheel_pos_rad: np.ndarray      # (2,) [left, right] rad
    wheel_vel_radps: np.ndarray    # (2,) [left, right] rad/s
    wheel_torque_nm: np.ndarray    # (2,) [left, right] Nm (estimated/measured)
    # 5-DOF SO-101 arm joint states (URDF radian convention)
    arm_q: np.ndarray              # (5,) rad
    arm_dq: np.ndarray             # (5,) rad/s
    arm_torque_nm: np.ndarray      # (5,) Nm (from qfrc_actuator in sim, Present_Current on real)
    # 1-DOF gripper jaw state
    gripper_q: float               # rad
    gripper_dq: float              # rad/s
    gripper_torque_nm: float       # Nm
    # IMU measurements (body frame)
    imu_gyro_radps: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    imu_acc_mps2: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 9.81], dtype=np.float64))
    # Contact force proxy (from gripper contact sensor in sim or current/FT estimator on real)
    gripper_contact_force_n: float = 0.0
    gripper_contact_wrench_world: np.ndarray = field(
        default_factory=lambda: np.zeros(3, dtype=np.float64)
    )


@dataclass(frozen=True)
class WholeBodyCommand:
    """Real-hardware-compatible whole-body actuator command.

    - base_vx_mps, base_wz_radps map directly to ROS 2 /cmd_vel (STM32 velocity loop).
    - arm_q_target maps directly to SO-101 Goal_Position (Feetech STS3215 servos).
    - gripper_q_target maps directly to SO-101 gripper Goal_Position.
    """

    base_vx_mps: float
    base_wz_radps: float
    arm_q_target: np.ndarray       # (5,) rad
    gripper_q_target: float        # rad

    @staticmethod
    def hold(state: WholeBodyState) -> WholeBodyCommand:
        return WholeBodyCommand(
            base_vx_mps=0.0,
            base_wz_radps=0.0,
            arm_q_target=state.arm_q.copy(),
            gripper_q_target=float(state.gripper_q),
        )


@dataclass(frozen=True)
class HandleEstimate:
    """Estimated 6-DOF drawer handle pose and pull axis in world frame.

    Separated from WholeBodyState so perception (ArUco / RGB-D / VLM) on real
    hardware and ground-truth or noisy perception in sim share one interface.
    """

    pos_world: np.ndarray          # (3,) handle grasp center [m]
    pull_dir_world: np.ndarray     # (3,) unit vector along drawer opening direction
    bar_axis_world: np.ndarray     # (3,) unit vector along horizontal handle bar
    drawer_open_m: float = 0.0     # estimated opening progress [m] (optional)


@runtime_checkable
class RobotBackend(Protocol):
    """Unified simulation / real-robot execution contract."""

    def get_state(self) -> WholeBodyState:
        """Read current whole-body proprioceptive state."""
        ...

    def apply_command(self, cmd: WholeBodyCommand) -> WholeBodyState:
        """Send command, advance one control step, and return updated state."""
        ...

    def stop(self) -> None:
        """Zero base velocity and hold safe arm posture."""
        ...
