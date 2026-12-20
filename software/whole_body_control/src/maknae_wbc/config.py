"""Typed configuration loader for Maknae whole-body control."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
REPO_ROOT = PACKAGE_ROOT.parents[1]
DEFAULT_CONFIG_PATH = PACKAGE_ROOT / "config" / "maknae_wbc.yaml"
DEFAULT_ROBOT_XML = REPO_ROOT / "hardware" / "mobile_base" / "models" / "sim" / "mobile_robot.xml"
DEFAULT_CABINET_XML = PACKAGE_ROOT / "assets" / "cabinet_drawer" / "model.xml"
DEFAULT_FRIDGE_XML = PACKAGE_ROOT / "assets" / "mini_fridge" / "model.xml"


@dataclass(frozen=True)
class RobotHardwareConfig:
    wheel_radius_m: float = 0.050
    wheel_separation_m: float = 0.264
    max_wheel_speed_mps: float = 0.76
    max_base_vx_mps: float = 0.35
    max_base_wz_radps: float = 1.00
    max_base_ax_mps2: float = 0.80
    max_base_awz_radps2: float = 2.50
    wheel_torque_limit_nm: float = 3.5
    wheel_velocity_kv: float = 6.0

    arm_joints: tuple[str, ...] = (
        "arm_shoulder_pan",
        "arm_shoulder_lift",
        "arm_elbow_flex",
        "arm_wrist_flex",
        "arm_wrist_roll",
    )
    gripper_joint: str = "arm_gripper"

    arm_torque_limit_nm: tuple[float, ...] = (1.8, 1.8, 1.8, 1.5, 1.2)
    gripper_torque_limit_nm: float = 2.4
    arm_kp: tuple[float, ...] = (28.0, 28.0, 28.0, 22.0, 18.0)
    arm_kv: tuple[float, ...] = (2.2, 2.2, 2.2, 1.8, 1.2)
    gripper_kp: float = 28.0
    gripper_kv: float = 2.0

    arm_max_vel_radps: tuple[float, ...] = (1.5, 1.4, 1.5, 1.8, 2.2)
    arm_max_acc_radps2: tuple[float, ...] = (6.0, 6.0, 6.0, 8.0, 10.0)
    arm_limit_margin_rad: float = 0.05

    arm_home_q: tuple[float, ...] = (0.0, -0.55, 0.90, -0.35, 0.0)
    arm_pull_brace_q: tuple[float, ...] = (0.0, 1.38, -1.18, -0.20, 0.0)
    gripper_open_q: float = 1.05
    gripper_close_q: float = -0.14

    @property
    def max_wheel_radps(self) -> float:
        return self.max_wheel_speed_mps / self.wheel_radius_m

    def arm_torque_limit_array(self) -> np.ndarray:
        return np.asarray(self.arm_torque_limit_nm, dtype=np.float64)

    def arm_max_vel_array(self) -> np.ndarray:
        return np.asarray(self.arm_max_vel_radps, dtype=np.float64)

    def arm_max_acc_array(self) -> np.ndarray:
        return np.asarray(self.arm_max_acc_radps2, dtype=np.float64)


@dataclass(frozen=True)
class WBCControllerConfig:
    ee_pos_gain: float = 5.5
    ee_rot_gain: float = 4.0
    max_ee_lin_vel_mps: float = 0.25
    max_ee_ang_vel_radps: float = 1.0
    ee_pos_weight: tuple[float, float, float] = (80.0, 80.0, 80.0)
    ee_rot_weight: tuple[float, float, float] = (12.0, 12.0, 12.0)
    posture_kp: float = 1.8
    posture_weight: tuple[float, ...] = (2.5, 3.0, 3.0, 2.5, 1.5)
    base_reg_weight: tuple[float, float] = (0.6, 1.2)
    arm_reg_weight: tuple[float, ...] = (0.25, 0.35, 0.35, 0.25, 0.15)
    smooth_weight_base: tuple[float, float] = (0.4, 0.6)
    smooth_weight_arm: tuple[float, ...] = (0.15, 0.15, 0.15, 0.12, 0.10)
    pull_mode_base_reg: tuple[float, float] = (0.15, 1.5)
    pull_mode_posture_weight: tuple[float, ...] = (8.0, 12.0, 12.0, 8.0, 4.0)
    torque_warn_ratio: float = 0.60
    torque_boost_scale: float = 4.0
    admittance_enabled: bool = True
    admittance_lat_gain: float = 0.003
    admittance_vert_gain: float = 0.002
    max_pos_cmd_lead_rad: float = 0.18


@dataclass(frozen=True)
class ControlLoopConfig:
    control_dt_s: float = 0.02
    sim_dt_s: float = 0.002
    wbc: WBCControllerConfig = field(default_factory=WBCControllerConfig)

    @property
    def n_substeps(self) -> int:
        return max(1, int(round(self.control_dt_s / self.sim_dt_s)))


@dataclass(frozen=True)
class DrawerTaskConfig:
    drawer_frictionloss_n: float = 16.0
    drawer_damping_ns_per_m: float = 14.0
    drawer_mass_kg: float = 4.5
    drawer_max_open_m: float = 0.34
    target_open_m: float = 0.28
    cabinet_x_m: float = 1.40
    cabinet_y_m: float = 0.00
    robot_init_x_m: float = 0.30
    robot_init_y_m: float = 0.00
    robot_init_yaw_rad: float = 0.00


@dataclass(frozen=True)
class WBCConfig:
    robot: RobotHardwareConfig = field(default_factory=RobotHardwareConfig)
    control: ControlLoopConfig = field(default_factory=ControlLoopConfig)
    drawer_task: DrawerTaskConfig = field(default_factory=DrawerTaskConfig)


def _tupleify(d: dict[str, Any]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for k, v in d.items():
        if isinstance(v, list):
            out[k] = tuple(v)
        else:
            out[k] = v
    return out


def load_config(path: str | Path | None = None) -> WBCConfig:
    cfg_path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    raw = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
    robot_cfg = RobotHardwareConfig(**_tupleify(raw.get("robot", {})))
    ctrl_raw = dict(raw.get("control", {}))
    wbc_raw = ctrl_raw.pop("wbc", {})
    wbc_cfg = WBCControllerConfig(**_tupleify(wbc_raw))
    ctrl_cfg = ControlLoopConfig(**ctrl_raw, wbc=wbc_cfg)
    drawer_cfg = DrawerTaskConfig(**_tupleify(raw.get("drawer_task", {})))
    return WBCConfig(robot=robot_cfg, control=ctrl_cfg, drawer_task=drawer_cfg)
