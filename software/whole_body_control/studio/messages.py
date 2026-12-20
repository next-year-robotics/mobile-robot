"""Shared Studio messages between sim_plugin.py and viewer_plugin.py."""
from __future__ import annotations

import dataclasses

from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class WBCConfigSnapshot(messages.Snapshot):
    """UI -> sim: live scene selection, controller mode, and physical parameters."""

    scene_kind: str = "fridge"          # "fridge" or "drawer"
    controller_mode: str = "wbc"        # "wbc" or "decoupled" (drawer)
    drawer_friction_n: float = 16.0     # Drawer Coulomb resistance [N]
    fridge_seal_n: float = 22.0         # Mini-fridge magnetic gasket breakaway force [N]
    target_open_m: float = 0.28         # Drawer target opening [m]
    robot_init_y_m: float = 0.0         # Lateral start offset [m]
    robot_init_yaw_deg: float = 0.0     # Heading offset [deg]
    auto_run: bool = True


@dataclasses.dataclass(frozen=True)
class ResetEpisodeEvent(messages.Event):
    """UI -> sim: rebuild/reset the episode with current config."""


@dataclasses.dataclass(frozen=True)
class WBCTelemetrySnapshot(messages.Snapshot):
    """sim -> UI: live whole-body control telemetry."""

    sim_time_s: float = 0.0
    scene_kind: str = "fridge"
    controller_mode: str = "wbc"
    phase: str = "PRE_GRASP"
    progress_val: float = 0.0           # drawer meters OR fridge degrees
    progress_target: float = 82.0
    progress_unit: str = "deg"
    base_vx_mps: float = 0.0
    base_wz_radps: float = 0.0
    arm_torque_pct: tuple[float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0)
    peak_arm_torque_pct: float = 0.0
    wheel_torque_nm: tuple[float, float] = (0.0, 0.0)
    contact_force_n: float = 0.0
    success: bool = False
    failure_reason: str = ""
