"""RL-ready Gymnasium environment for Maknae whole-body drawer opening.

Designed for sim2real policy learning:
  - Uses the exact same MuJoCoWholeBodyBackend and hardware actuator limits.
  - Supports two action interfaces:
      1. 'wbc_residual' (default, recommended for sim2real):
         6-D normalized policy action in [-1, 1] specifying task-space EE delta
         [dx, dy, dz, dyaw], base linear velocity bias, and gripper command,
         filtered through WholeBodyQPController to guarantee non-holonomic
         feasibility, joint/velocity/acceleration safety, and wheel-speed bounds.
      2. 'direct_velocity':
         8-D normalized action [v, wz, dq_arm(5), gripper] mapped directly to
         WholeBodyCommand (for end-to-end whole-body RL experiments).
  - Supports domain randomization (drawer friction, mass, arm torque, wheel
    traction, initial robot pose, handle perception noise).
"""
from __future__ import annotations

from typing import Any, Literal

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from maknae_wbc.config import WBCConfig, load_config
from maknae_wbc.controllers.wbc_qp import WholeBodyQPController, WholeBodyTarget
from maknae_wbc.interfaces.types import HandleEstimate, WholeBodyCommand, WholeBodyState
from maknae_wbc.model.kinematics import WholeBodyKinematics
from maknae_wbc.sim.mujoco_backend import MuJoCoWholeBodyBackend
from maknae_wbc.sim.scene_builder import SceneOverrides
from maknae_wbc.tasks.drawer_opening import desired_grasp_rotation


class MaknaeDrawerEnv(gym.Env):
    """Gymnasium environment for whole-body heavy drawer opening."""

    metadata = {"render_modes": ["rgb_array"], "render_fps": 25}

    def __init__(
        self,
        cfg: WBCConfig | None = None,
        action_mode: Literal["wbc_residual", "direct_velocity"] = "wbc_residual",
        randomize: bool = False,
        max_episode_steps: int = 350,
        render_mode: str | None = None,
        overrides: SceneOverrides | None = None,
    ) -> None:
        super().__init__()
        self.cfg = cfg or load_config()
        self.action_mode = action_mode
        self.randomize = randomize
        self.max_episode_steps = int(max_episode_steps)
        self.render_mode = render_mode
        self._base_overrides = overrides or SceneOverrides()

        self.backend = MuJoCoWholeBodyBackend(self.cfg, overrides=self._base_overrides)
        self.kin = WholeBodyKinematics(self.cfg.robot)
        self.wbc = WholeBodyQPController(self.cfg, self.kin)
        self._renderer: Any = None

        # Observation vector (34 floats):
        #   base_vx, base_wz (2)
        #   arm_q (5), arm_dq (5), arm_torque_ratio (5)
        #   gripper_q, gripper_tau_ratio (2)
        #   ee_pos_rel_handle_in_ee (3), pull_dir_in_ee (3)
        #   contact_force_norm (1), contact_wrench_in_ee (3)
        #   drawer_open_m (1), target_open_m (1)
        #   imu_gyro (3)
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(34,), dtype=np.float32
        )

        if action_mode == "wbc_residual":
            # [d_ee_x, d_ee_y, d_ee_z, d_ee_yaw, base_vx_bias, gripper_norm]
            self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(6,), dtype=np.float32)
        elif action_mode == "direct_velocity":
            # [base_vx, base_wz, dq_arm(5), gripper_norm]
            self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(8,), dtype=np.float32)
        else:
            raise ValueError(f"Unknown action_mode: {action_mode}")

        self._step_count = 0
        self._prev_open_m = 0.0
        self._prev_action = np.zeros(self.action_space.shape, dtype=np.float64)
        self._arm_q_cmd = np.asarray(self.cfg.robot.arm_home_q, dtype=np.float64)
        self._state: WholeBodyState | None = None
        self._handle: HandleEstimate | None = None

    def _sample_overrides(self) -> SceneOverrides:
        if not self.randomize:
            return self._base_overrides
        rng = self.np_random
        dt = self.cfg.drawer_task
        return SceneOverrides(
            drawer_frictionloss_n=float(rng.uniform(10.0, 22.0)),
            drawer_damping_ns_per_m=float(rng.uniform(10.0, 18.0)),
            drawer_mass_scale=float(rng.uniform(0.75, 1.35)),
            arm_torque_scale=float(rng.uniform(0.85, 1.15)),
            wheel_friction=float(rng.uniform(1.0, 1.6)),
            cabinet_x_m=dt.cabinet_x_m,
            cabinet_y_m=dt.cabinet_y_m,
            robot_init_x_m=float(dt.robot_init_x_m + rng.uniform(-0.10, 0.10)),
            robot_init_y_m=float(dt.robot_init_y_m + rng.uniform(-0.10, 0.10)),
            robot_init_yaw_rad=float(dt.robot_init_yaw_rad + rng.uniform(-0.18, 0.18)),
        )

    def _get_obs(self, state: WholeBodyState, handle: HandleEstimate) -> np.ndarray:
        hw = self.cfg.robot
        self.kin.update(state.base_pos_xy, state.base_yaw, state.arm_q, state.gripper_q)
        ee_pos, ee_rot = self.kin.grasp_pose()

        rel_handle_ee = ee_rot.T @ (handle.pos_world - ee_pos)
        pull_dir_ee = ee_rot.T @ handle.pull_dir_world
        contact_ee = ee_rot.T @ state.gripper_contact_wrench_world
        tau_ratio = state.arm_torque_nm / np.maximum(hw.arm_torque_limit_array(), 1e-6)
        grip_tau_ratio = state.gripper_torque_nm / max(hw.gripper_torque_limit_nm, 1e-6)

        obs = np.concatenate(
            [
                np.array([state.base_vel_vx, state.base_vel_wz]),
                state.arm_q,
                state.arm_dq,
                tau_ratio,
                np.array([state.gripper_q, grip_tau_ratio]),
                rel_handle_ee,
                pull_dir_ee,
                np.array([state.gripper_contact_force_n / 20.0]),
                contact_ee / 20.0,
                np.array([handle.drawer_open_m, self.cfg.drawer_task.target_open_m]),
                state.imu_gyro_radps,
            ]
        )
        return obs.astype(np.float32)

    def reset(
        self,
        *,
        seed: int | None = None,
        options: dict[str, Any] | None = None,
    ) -> tuple[np.ndarray, dict[str, Any]]:
        super().reset(seed=seed)
        ov = self._sample_overrides()
        rebuild = self.randomize or (options is not None and options.get("rebuild", False))
        self._state = self.backend.reset(overrides=ov if rebuild else None, rebuild=rebuild)
        self.wbc.reset(self._state)
        self._handle = self.backend.get_handle_estimate()
        self._step_count = 0
        self._prev_open_m = self._handle.drawer_open_m
        self._prev_action = np.zeros(self.action_space.shape, dtype=np.float64)
        self._arm_q_cmd = self._state.arm_q.copy()

        obs = self._get_obs(self._state, self._handle)
        info = {
            "drawer_open_m": self._handle.drawer_open_m,
            "is_success": False,
        }
        return obs, info

    def step(
        self,
        action: np.ndarray,
    ) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        assert self._state is not None and self._handle is not None
        act = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        hw = self.cfg.robot
        dt = self.cfg.control.control_dt_s

        if self.action_mode == "wbc_residual":
            self.kin.update(
                self._state.base_pos_xy,
                self._state.base_yaw,
                self._state.arm_q,
                self._state.gripper_q,
            )
            ee_pos, _ = self.kin.grasp_pose()
            base_rot = desired_grasp_rotation(self._handle)
            dyaw = float(act[3]) * 0.35
            c, s = np.cos(dyaw), np.sin(dyaw)
            rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
            target_pos = ee_pos + act[0:3] * 0.06
            grip_q = float(
                hw.gripper_close_q
                + 0.5 * (act[5] + 1.0) * (hw.gripper_open_q - hw.gripper_close_q)
            )
            mode = "HEAVY_PULL" if self._state.gripper_contact_force_n > 1.0 else "FREE_SPACE"
            target = WholeBodyTarget(
                ee_pos_world=target_pos,
                ee_rot_world=rz @ base_rot,
                gripper_q_target=grip_q,
                posture_q_ref=np.asarray(hw.arm_pull_brace_q, dtype=np.float64),
                mode=mode,
                pull_dir_world=self._handle.pull_dir_world,
                base_vx_bias=float(act[4]) * 0.18,
            )
            cmd = self.wbc.compute(self._state, target)
        else:
            vx = float(act[0]) * hw.max_base_vx_mps
            wz = float(act[1]) * hw.max_base_wz_radps
            dq = act[2:7] * hw.arm_max_vel_array()
            self._arm_q_cmd = np.clip(
                self._arm_q_cmd + dq * dt,
                self.kin.arm_lower_limits,
                self.kin.arm_upper_limits,
            )
            grip_q = float(
                hw.gripper_close_q
                + 0.5 * (act[7] + 1.0) * (hw.gripper_open_q - hw.gripper_close_q)
            )
            cmd = WholeBodyCommand(
                base_vx_mps=vx,
                base_wz_radps=wz,
                arm_q_target=self._arm_q_cmd.copy(),
                gripper_q_target=grip_q,
            )

        self._state = self.backend.apply_command(cmd)
        self._handle = self.backend.get_handle_estimate()
        self._step_count += 1

        # Dense + sparse sim2real reward
        ee_pos, _ = self.backend.get_ee_pose()
        dist_handle = float(np.linalg.norm(ee_pos - self._handle.pos_world))
        open_m = self._handle.drawer_open_m
        d_open = open_m - self._prev_open_m
        self._prev_open_m = open_m

        tau_ratio = np.abs(self._state.arm_torque_nm) / np.maximum(hw.arm_torque_limit_array(), 1e-6)
        arm_overload_pen = float(np.sum(np.maximum(tau_ratio - 0.75, 0.0) ** 2))
        action_smooth_pen = float(np.mean((act - self._prev_action) ** 2))
        self._prev_action = act.copy()

        r_reach = -1.5 * dist_handle + 0.5 * float(np.exp(-8.0 * dist_handle))
        r_grasp = 0.35 if (dist_handle < 0.035 and self._state.gripper_contact_force_n > 1.0) else 0.0
        r_progress = 60.0 * d_open + 4.0 * open_m
        r_reg = -0.5 * arm_overload_pen - 0.05 * action_smooth_pen

        is_success = open_m >= self.cfg.drawer_task.target_open_m
        r_bonus = 25.0 if is_success else 0.0
        reward = float(r_reach + r_grasp + r_progress + r_reg + r_bonus)

        terminated = bool(is_success)
        truncated = self._step_count >= self.max_episode_steps
        obs = self._get_obs(self._state, self._handle)
        info = {
            "drawer_open_m": open_m,
            "dist_handle_m": dist_handle,
            "max_arm_torque_ratio": float(np.max(tau_ratio)),
            "contact_force_n": self._state.gripper_contact_force_n,
            "is_success": is_success,
        }
        return obs, reward, terminated, truncated, info

    def render(self) -> np.ndarray | None:
        if self.render_mode != "rgb_array":
            return None
        import mujoco

        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.backend.model, height=480, width=640)
        self._renderer.update_scene(self.backend.data, camera="iso_view")
        return self._renderer.render().copy()

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
