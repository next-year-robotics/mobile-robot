"""ROS 2 + Feetech real-robot backend skeleton for sim2real deployment on RPi5.

Implements the exact same RobotBackend protocol as MuJoCoWholeBodyBackend:
  - Base commands -> /cmd_vel (geometry_msgs/Twist) -> STM32 velocity loop
  - Base state    <- /odom (nav_msgs/Odometry) + /imu/data (sensor_msgs/Imu)
  - Arm commands  -> Feetech STS3215 Goal_Position (rad -> deg calibration)
  - Arm state     <- Feetech STS3215 Present_Position / Present_Current

Requires rclpy and lerobot/scservo_sdk only when instantiated on hardware.
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from maknae_wbc.config import RobotHardwareConfig
from maknae_wbc.interfaces.types import WholeBodyCommand, WholeBodyState


def twist_to_wheel_radps(
    vx_mps: float,
    wz_radps: float,
    wheel_radius_m: float,
    wheel_separation_m: float,
    max_wheel_radps: float,
) -> tuple[float, float]:
    """Match STM32 firmware base_kin_twist_to_tps proportional wheel saturation.

    When either wheel exceeds max_wheel_radps, both wheels are scaled by the
    same ratio so turning radius is preserved (no unintended curvature drift).
    """
    if not (math.isfinite(vx_mps) and math.isfinite(wz_radps)):
        return 0.0, 0.0
    v_left = vx_mps - 0.5 * wheel_separation_m * wz_radps
    v_right = vx_mps + 0.5 * wheel_separation_m * wz_radps
    w_left = v_left / wheel_radius_m
    w_right = v_right / wheel_radius_m
    peak = max(abs(w_left), abs(w_right))
    if peak > max_wheel_radps > 0.0:
        scale = max_wheel_radps / peak
        w_left *= scale
        w_right *= scale
    return float(w_left), float(w_right)


class Ros2HardwareBackend:
    """Adapter bridging WholeBodyCommand/State to Maknae ROS 2 Jazzy + SO-101 bus."""

    # STS3215 current-to-torque rough conversion (12V, ~2.9 Nm at ~2.5 A stall)
    STS3215_NM_PER_AMP = 1.15

    def __init__(
        self,
        hw_cfg: RobotHardwareConfig,
        ros_node: Any = None,
        arm_bus: Any = None,
        cmd_vel_topic: str = "/cmd_vel",
    ) -> None:
        self.hw_cfg = hw_cfg
        self.ros_node = ros_node
        self.arm_bus = arm_bus
        self.cmd_vel_topic = cmd_vel_topic
        self._cmd_pub: Any = None
        self._last_state: WholeBodyState | None = None

        if ros_node is not None:
            from geometry_msgs.msg import Twist  # type: ignore[import-not-found]

            self._twist_cls = Twist
            self._cmd_pub = ros_node.create_publisher(Twist, cmd_vel_topic, 10)

    def get_state(self) -> WholeBodyState:
        if self._last_state is None:
            raise RuntimeError(
                "Ros2HardwareBackend requires live ROS /odom & SO-101 bus callbacks "
                "before get_state() can be queried."
            )
        return self._last_state

    def apply_command(self, cmd: WholeBodyCommand) -> WholeBodyState:
        vx = float(np.clip(cmd.base_vx_mps, -self.hw_cfg.max_base_vx_mps, self.hw_cfg.max_base_vx_mps))
        wz = float(np.clip(cmd.base_wz_radps, -self.hw_cfg.max_base_wz_radps, self.hw_cfg.max_base_wz_radps))
        if self._cmd_pub is not None:
            msg = self._twist_cls()
            msg.linear.x = vx
            msg.angular.z = wz
            self._cmd_pub.publish(msg)
        if self.arm_bus is not None:
            goal_deg = {
                name.removeprefix("arm_"): math.degrees(float(val))
                for name, val in zip(self.hw_cfg.arm_joints, cmd.arm_q_target)
            }
            goal_deg["gripper"] = math.degrees(float(cmd.gripper_q_target))
            self.arm_bus.write(goal_deg)
        return self.get_state()

    def stop(self) -> None:
        if self._cmd_pub is not None:
            msg = self._twist_cls()
            self._cmd_pub.publish(msg)
