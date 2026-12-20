"""Asymmetric Actor-Critic RL environment for Maknae mini-fridge door opening.

Designed specifically for Seraph GPU training -> Raspberry Pi 5 Sim2Real:
  - Action space (8-D, 25 Hz): [base_vx, base_wz, dq_arm(5), gripper_norm]
    filtered with EMA smoothing, STM32 wheel-speed saturation, and STS3215
    bounded-lead position integration -> directly outputs WholeBodyCommand.
  - Actor observation (156-D = 4-frame history x 39-D): 100% real-robot
    observable (odom twist, IMU, arm q/dq/torque_ratio, gripper q/torque,
    noisy initial fridge lip pose transformed into EE frame, prev action).
  - Critic privileged observation (174-D = Actor obs + 18-D privileged sim state)
    exposed via info["critic_obs"] for fast, low-variance Asymmetric PPO training.
  - 4-stage automatic curriculum ramping magnetic gasket breakaway force from
    [4-8 N] -> [8-15 N] -> [14-22 N] -> [16-28 N] + full Domain Randomization.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Any

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from maknae_wbc.config import WBCConfig, load_config
from maknae_wbc.interfaces.types import WholeBodyCommand, WholeBodyState
from maknae_wbc.model.kinematics import WholeBodyKinematics
from maknae_wbc.sim.fridge_scene import FridgeSceneOverrides, MuJoCoFridgeBackend


@dataclass(frozen=True)
class FridgeCurriculumStage:
    seal_force_range_n: tuple[float, float]
    hinge_friction_range_nm: tuple[float, float]
    hinge_bias_range_nm: tuple[float, float]
    init_x_jitter_m: float
    init_y_jitter_m: float
    init_yaw_jitter_rad: float
    vision_pos_noise_m: float
    vision_yaw_noise_rad: float
    arm_torque_scale_range: tuple[float, float]
    wheel_friction_range: tuple[float, float]


CURRICULUM_STAGES: tuple[FridgeCurriculumStage, ...] = (
    # Stage 0: Bootstrap hook + arc coordination with mild magnetic seal
    FridgeCurriculumStage(
        seal_force_range_n=(4.0, 8.0),
        hinge_friction_range_nm=(0.20, 0.40),
        hinge_bias_range_nm=(0.0, 0.10),
        init_x_jitter_m=0.04,
        init_y_jitter_m=0.05,
        init_yaw_jitter_rad=math.radians(4.0),
        vision_pos_noise_m=0.005,
        vision_yaw_noise_rad=math.radians(1.5),
        arm_torque_scale_range=(0.95, 1.05),
        wheel_friction_range=(1.20, 1.45),
    ),
    # Stage 1: Moderate magnetic gasket + wider arrival zone
    FridgeCurriculumStage(
        seal_force_range_n=(8.0, 15.0),
        hinge_friction_range_nm=(0.25, 0.55),
        hinge_bias_range_nm=(0.05, 0.20),
        init_x_jitter_m=0.06,
        init_y_jitter_m=0.09,
        init_yaw_jitter_rad=math.radians(7.0),
        vision_pos_noise_m=0.012,
        vision_yaw_noise_rad=math.radians(2.5),
        arm_torque_scale_range=(0.90, 1.10),
        wheel_friction_range=(1.05, 1.50),
    ),
    # Stage 2: Realistic mini-fridge seal + vision noise
    FridgeCurriculumStage(
        seal_force_range_n=(14.0, 22.0),
        hinge_friction_range_nm=(0.25, 0.70),
        hinge_bias_range_nm=(0.05, 0.30),
        init_x_jitter_m=0.08,
        init_y_jitter_m=0.13,
        init_yaw_jitter_rad=math.radians(10.0),
        vision_pos_noise_m=0.020,
        vision_yaw_noise_rad=math.radians(3.5),
        arm_torque_scale_range=(0.85, 1.15),
        wheel_friction_range=(0.95, 1.55),
    ),
    # Stage 3: Full Sim2Real stress DR (up to 28 N gasket, +/-16 cm, +/-12 deg, +/-2.5 cm vision noise)
    FridgeCurriculumStage(
        seal_force_range_n=(16.0, 28.0),
        hinge_friction_range_nm=(0.20, 0.85),
        hinge_bias_range_nm=(0.0, 0.40),
        init_x_jitter_m=0.10,
        init_y_jitter_m=0.16,
        init_yaw_jitter_rad=math.radians(12.0),
        vision_pos_noise_m=0.025,
        vision_yaw_noise_rad=math.radians(4.5),
        arm_torque_scale_range=(0.82, 1.15),
        wheel_friction_range=(0.90, 1.60),
    ),
)

SINGLE_FRAME_ACTOR_DIM = 39
PRIVILEGED_EXTRA_DIM = 18


class MaknaeFridgeEnv(gym.Env):
    """Whole-body RL environment for opening Maknae's 472x492x450 mm mini-fridge."""

    metadata = {"render_modes": ["rgb_array"], "render_fps": 25}
    REWARD_VERSION = "v2_potential_no_farming"

    def __init__(
        self,
        cfg: WBCConfig | None = None,
        curriculum_level: int = 0,
        max_episode_steps: int = 250,  # 10.0 s at 25 Hz
        target_open_deg: float = 82.0,
        history_len: int = 4,
        action_ema: float = 0.60,
        fridge_free: bool = False,
        render_mode: str | None = None,
        fixed_overrides: FridgeSceneOverrides | None = None,
    ) -> None:
        super().__init__()
        self.cfg = cfg or load_config()
        self.curriculum_level = int(np.clip(curriculum_level, 0, len(CURRICULUM_STAGES) - 1))
        self.max_episode_steps = int(max_episode_steps)
        self.target_open_rad = math.radians(float(target_open_deg))
        self.history_len = int(history_len)
        self.action_ema = float(action_ema)
        self.fridge_free = bool(fridge_free)
        self.render_mode = render_mode
        self._fixed_overrides = fixed_overrides

        init_ov = fixed_overrides or FridgeSceneOverrides(fridge_free=self.fridge_free)
        self.backend = MuJoCoFridgeBackend(self.cfg, overrides=init_ov)
        self.kin = WholeBodyKinematics(self.cfg.robot)
        self._renderer: Any = None

        self.actor_obs_dim = SINGLE_FRAME_ACTOR_DIM * self.history_len
        self.critic_obs_dim = self.actor_obs_dim + PRIVILEGED_EXTRA_DIM

        self.observation_space = spaces.Box(
            low=-10.0, high=10.0, shape=(self.actor_obs_dim,), dtype=np.float32
        )
        # 8-D direct whole-body action: [base_vx, base_wz, dq_arm(5), gripper_norm]
        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(8,), dtype=np.float32)

        self._arm_lo = self.kin.arm_lower_limits
        self._arm_hi = self.kin.arm_upper_limits
        self._arm_mid = 0.5 * (self._arm_lo + self._arm_hi)
        self._arm_half = np.maximum(0.5 * (self._arm_hi - self._arm_lo), 1e-4)

        self._step_count = 0
        self._state: WholeBodyState | None = None
        self._arm_q_cmd = np.zeros(5, dtype=np.float64)
        self._filtered_act = np.zeros(8, dtype=np.float64)
        self._prev_act = np.zeros(8, dtype=np.float64)
        self._history: deque[np.ndarray] = deque(maxlen=self.history_len)

        # Noisy one-shot fridge lip estimate captured at episode start (matches real camera!)
        self._perceived_lip_world = np.zeros(3, dtype=np.float64)
        self._perceived_normal_world = np.array([-1.0, 0.0, 0.0], dtype=np.float64)

        # Potential-based reward & milestone trackers
        self._prev_door_rad = 0.0
        self._prev_dist_lip = 0.5
        self._cracked_bonus_given = False
        self._deg30_bonus_given = False
        self._deg60_bonus_given = False
        self._deg75_bonus_given = False
        self._hold_open_steps = 0
        self._peak_arm_tau_ratio = 0.0
        self._max_door_rad = 0.0

    def set_curriculum_level(self, level: int) -> int:
        self.curriculum_level = int(np.clip(level, 0, len(CURRICULUM_STAGES) - 1))
        return self.curriculum_level

    def _sample_overrides(self) -> FridgeSceneOverrides:
        if self._fixed_overrides is not None:
            return self._fixed_overrides
        st = CURRICULUM_STAGES[self.curriculum_level]
        rng = self.np_random
        return FridgeSceneOverrides(
            magnetic_seal_force_n=float(rng.uniform(*st.seal_force_range_n)),
            magnetic_seal_decay_rad=float(rng.uniform(0.018, 0.028)),
            hinge_frictionloss_nm=float(rng.uniform(*st.hinge_friction_range_nm)),
            hinge_damping=float(rng.uniform(0.30, 0.65)),
            hinge_closing_bias_nm=float(rng.uniform(*st.hinge_bias_range_nm)),
            arm_torque_scale=float(rng.uniform(*st.arm_torque_scale_range)),
            wheel_friction=float(rng.uniform(*st.wheel_friction_range)),
            fridge_free=self.fridge_free,
            robot_init_x_m=float(0.55 + rng.uniform(-st.init_x_jitter_m, st.init_x_jitter_m)),
            robot_init_y_m=float(0.10 + rng.uniform(-st.init_y_jitter_m, st.init_y_jitter_m)),
            robot_init_yaw_rad=float(rng.uniform(-st.init_yaw_jitter_rad, st.init_yaw_jitter_rad)),
        )

    def _lip_world_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """Ground-truth top catch lip center and outward opening normal in world frame."""
        pocket_p, pocket_r = self.backend.get_pocket_pose_world()
        out_dir = pocket_r[:, 0].copy()
        out_dir /= max(1e-9, float(np.linalg.norm(out_dir)))
        lip_p = pocket_p + 0.018 * out_dir
        return lip_p, out_dir

    def _build_single_frame_actor_obs(self, state: WholeBodyState) -> np.ndarray:
        hw = self.cfg.robot
        self.kin.update(state.base_pos_xy, state.base_yaw, state.arm_q, state.gripper_q)
        ee_pos, ee_rot = self.kin.grasp_pose()

        # Transform episode-start vision estimate into current EE frame (100% real-robot legal!)
        rel_lip_ee = ee_rot.T @ (self._perceived_lip_world - ee_pos)
        normal_ee = ee_rot.T @ self._perceived_normal_world

        arm_q_norm = (state.arm_q - self._arm_mid) / self._arm_half
        arm_tau_ratio = state.arm_torque_nm / np.maximum(hw.arm_torque_limit_array(), 1e-6)
        grip_norm = (
            2.0 * (state.gripper_q - hw.gripper_close_q) / max(hw.gripper_open_q - hw.gripper_close_q, 1e-4)
            - 1.0
        )
        grip_tau_ratio = state.gripper_torque_nm / max(hw.gripper_torque_limit_nm, 1e-6)
        acc_centered = (state.imu_acc_mps2 - np.array([0.0, 0.0, 9.81])) / 10.0

        frame = np.concatenate(
            [
                np.array([state.base_vel_vx / 0.35, state.base_vel_wz / 1.0]),
                state.imu_gyro_radps / 2.0,
                acc_centered,
                arm_q_norm,
                state.arm_dq / 2.0,
                arm_tau_ratio,
                np.array([grip_norm, grip_tau_ratio]),
                rel_lip_ee,
                normal_ee,
                self._filtered_act,
            ]
        )
        return np.clip(frame, -10.0, 10.0).astype(np.float32)

    def _build_privileged_obs(self, state: WholeBodyState, actor_obs: np.ndarray) -> np.ndarray:
        ov = self.backend.overrides
        ee_pos, ee_rot = self.backend.get_ee_pose()
        true_lip, true_out = self._lip_world_pose()

        rel_true_lip_ee = ee_rot.T @ (true_lip - ee_pos)
        true_out_ee = ee_rot.T @ true_out
        contact_ee = ee_rot.T @ state.gripper_contact_wrench_world
        door_rad = self.backend.get_door_angle_rad()
        door_vel = self.backend.get_door_vel_radps()
        chassis_f = self.backend.get_chassis_impact_force_n()

        base_rel_fridge = state.base_pos_xy - np.array([ov.fridge_x_m, ov.fridge_y_m])

        priv = np.concatenate(
            [
                np.array(
                    [
                        door_rad / 1.57,
                        door_vel / 2.0,
                        ov.magnetic_seal_force_n / 30.0,
                        ov.hinge_frictionloss_nm / 1.0,
                        ov.wheel_friction / 1.5,
                        state.gripper_contact_force_n / 30.0,
                        chassis_f / 30.0,
                    ]
                ),
                rel_true_lip_ee,
                true_out_ee,
                contact_ee / 30.0,
                base_rel_fridge,
            ]
        )
        return np.clip(np.concatenate([actor_obs, priv.astype(np.float32)]), -10.0, 10.0).astype(
            np.float32
        )

    def reset(
        self,
        *,
        seed: int | None = None,
        options: dict[str, Any] | None = None,
    ) -> tuple[np.ndarray, dict[str, Any]]:
        super().reset(seed=seed)
        if options and "curriculum_level" in options:
            self.set_curriculum_level(int(options["curriculum_level"]))

        ov = self._sample_overrides()
        # Mild arm starting pose jitter for robustness
        rng = self.np_random
        init_arm_q = np.array([0.0, 0.35, -0.35, 0.55, 0.0], dtype=np.float64) + rng.uniform(
            -0.08, 0.08, size=5
        )
        init_arm_q = np.clip(init_arm_q, self._arm_lo + 0.05, self._arm_hi - 0.05)

        self._state = self.backend.reset(
            overrides=ov,
            rebuild=False,
            init_arm_q=init_arm_q,
            init_gripper_q=0.65,
        )
        self._arm_q_cmd = self._state.arm_q.copy()
        self._filtered_act = np.zeros(8, dtype=np.float64)
        self._prev_act = np.zeros(8, dtype=np.float64)
        self._step_count = 0

        # Simulate noisy initial fridge handle perception from camera (fixed for episode!)
        st = CURRICULUM_STAGES[self.curriculum_level]
        true_lip, true_out = self._lip_world_pose()
        if self._fixed_overrides is None:
            pos_noise = rng.normal(0.0, st.vision_pos_noise_m, size=3)
            yaw_noise = float(rng.normal(0.0, st.vision_yaw_noise_rad))
        else:
            pos_noise = np.zeros(3)
            yaw_noise = 0.0
        cy, sy = math.cos(yaw_noise), math.sin(yaw_noise)
        rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        self._perceived_lip_world = true_lip + pos_noise
        self._perceived_normal_world = rz @ true_out

        # Fill history buffer with initial frame
        self._history.clear()
        f0 = self._build_single_frame_actor_obs(self._state)
        for _ in range(self.history_len):
            self._history.append(f0.copy())

        self._prev_door_rad = 0.0
        ee_init, _ = self.backend.get_ee_pose()
        self._prev_dist_lip = float(np.linalg.norm(ee_init - true_lip))
        self._cracked_bonus_given = False
        self._deg30_bonus_given = False
        self._deg60_bonus_given = False
        self._deg75_bonus_given = False
        self._hold_open_steps = 0
        self._peak_arm_tau_ratio = 0.0
        self._max_door_rad = 0.0

        actor_obs = np.concatenate(list(self._history), axis=0)
        critic_obs = self._build_privileged_obs(self._state, actor_obs)
        info = {
            "critic_obs": critic_obs,
            "door_angle_deg": 0.0,
            "seal_force_n": ov.magnetic_seal_force_n,
            "curriculum_level": self.curriculum_level,
            "is_success": False,
        }
        return actor_obs, info

    def step(
        self,
        action: np.ndarray,
    ) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        assert self._state is not None
        raw_act = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        self._prev_act = self._filtered_act.copy()
        self._filtered_act = self.action_ema * raw_act + (1.0 - self.action_ema) * self._filtered_act

        hw = self.cfg.robot
        dt = self.backend.overrides.control_dt_s
        act = self._filtered_act

        vx = float(act[0]) * 0.30
        wz = float(act[1]) * 0.90
        dq_scale = np.array([1.2, 1.2, 1.2, 1.5, 1.8], dtype=np.float64)
        dq = act[2:7] * dq_scale
        lead = self.cfg.control.wbc.max_pos_cmd_lead_rad
        q_next = self._arm_q_cmd + dq * dt
        q_next = np.clip(q_next, self._state.arm_q - lead, self._state.arm_q + lead)
        q_next = np.clip(q_next, self._arm_lo, self._arm_hi)
        self._arm_q_cmd = q_next

        grip_q = float(
            hw.gripper_close_q
            + 0.5 * (act[7] + 1.0) * (hw.gripper_open_q - hw.gripper_close_q)
        )
        cmd = WholeBodyCommand(
            base_vx_mps=vx,
            base_wz_radps=wz,
            arm_q_target=q_next.copy(),
            gripper_q_target=grip_q,
        )

        self._state = self.backend.apply_command(cmd)
        self._step_count += 1

        # Compute reward
        ee_pos, _ = self.backend.get_ee_pose()
        true_lip, _ = self._lip_world_pose()
        dist_lip = float(np.linalg.norm(ee_pos - true_lip))
        theta = self.backend.get_door_angle_rad()
        d_theta = theta - self._prev_door_rad
        self._max_door_rad = max(self._max_door_rad, theta)

        # Stage A: Reach & hook top pocket lip (potential-dominant; fades out by 15 deg
        # so camping at theta=0 can never compete with opening the door)
        reach_fade = float(np.clip(1.0 - theta / math.radians(15.0), 0.0, 1.0))
        d_dist = float(np.clip(self._prev_dist_lip - dist_lip, -0.05, 0.05))
        r_reach_pot = reach_fade * 10.0 * d_dist
        r_reach_dense = reach_fade * (
            0.06 * math.exp(-4.5 * dist_lip) + 0.10 * math.exp(-16.0 * dist_lip)
        )
        r_hook = (
            reach_fade * 0.12
            if (dist_lip < 0.060 and self._state.gripper_contact_force_n > 1.5)
            else 0.0
        )

        # Stage B: Break nonlinear magnetic gasket (0 -> 6 deg potential + one-time milestones)
        crack_cap = math.radians(6.0)
        d_crack = min(theta, crack_cap) - min(self._prev_door_rad, crack_cap)
        r_crack = 55.0 * d_crack
        r_milestones = 0.0
        if not self._cracked_bonus_given and theta >= math.radians(5.0):
            self._cracked_bonus_given = True
            r_milestones += 6.0
        if not self._deg30_bonus_given and theta >= math.radians(30.0):
            self._deg30_bonus_given = True
            r_milestones += 5.0
        if not self._deg60_bonus_given and theta >= math.radians(60.0):
            self._deg60_bonus_given = True
            r_milestones += 7.0
        if not self._deg75_bonus_given and theta >= math.radians(75.0):
            self._deg75_bonus_given = True
            r_milestones += 8.0

        # Stage C: Pure potential-based arc opening + hold-open + speed-weighted terminal success
        # (NO per-step open_frac reward -> eliminates early-termination reward farming at 79 deg!)
        r_open = 28.0 * d_theta
        r_hold_step = 0.0
        if theta >= self.target_open_rad:
            self._hold_open_steps += 1
            r_hold_step = 2.0
        else:
            self._hold_open_steps = 0

        is_success = self._hold_open_steps >= 5
        rem_steps = max(0, self.max_episode_steps - self._step_count)
        r_success = (80.0 + 0.15 * rem_steps) if is_success else 0.0

        # Stage D: Time urgency + Sim2Real hardware safety & whole-body torque sharing
        r_time = -0.05

        tau_ratios = np.abs(self._state.arm_torque_nm) / np.maximum(hw.arm_torque_limit_array(), 1e-6)
        cur_max_tau = float(np.max(tau_ratios))
        self._peak_arm_tau_ratio = max(self._peak_arm_tau_ratio, cur_max_tau)
        r_arm_overload = (
            -3.5 * float(np.sum(np.maximum(tau_ratios - 0.70, 0.0) ** 2))
            - 0.35 * max(cur_max_tau - 0.85, 0.0)
        )

        chassis_f = self.backend.get_chassis_impact_force_n()
        r_chassis_slam = -1.2 * min(max(chassis_f - 15.0, 0.0) / 30.0, 2.0)

        r_smooth = -0.06 * float(np.mean((self._filtered_act - self._prev_act) ** 2))
        r_energy = -0.008 * float(np.mean(self._filtered_act ** 2))

        self._prev_door_rad = theta
        self._prev_dist_lip = dist_lip
        reward = float(
            r_reach_pot
            + r_reach_dense
            + r_hook
            + r_crack
            + r_milestones
            + r_open
            + r_hold_step
            + r_success
            + r_time
            + r_arm_overload
            + r_chassis_slam
            + r_smooth
            + r_energy
        )

        # Update stacked actor history + privileged critic obs
        self._history.append(self._build_single_frame_actor_obs(self._state))
        actor_obs = np.concatenate(list(self._history), axis=0)
        critic_obs = self._build_privileged_obs(self._state, actor_obs)

        terminated = bool(is_success)
        truncated = self._step_count >= self.max_episode_steps
        info = {
            "critic_obs": critic_obs,
            "door_angle_deg": math.degrees(theta),
            "max_door_angle_deg": math.degrees(self._max_door_rad),
            "dist_lip_m": dist_lip,
            "seal_force_n": self.backend.overrides.magnetic_seal_force_n,
            "peak_arm_torque_ratio": self._peak_arm_tau_ratio,
            "contact_force_n": self._state.gripper_contact_force_n,
            "chassis_impact_n": chassis_f,
            "curriculum_level": self.curriculum_level,
            "is_success": is_success,
        }
        return actor_obs, reward, terminated, truncated, info

    def render(self) -> np.ndarray | None:
        if self.render_mode != "rgb_array":
            return None
        import mujoco

        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.backend.model, height=480, width=640)
        opt = mujoco.MjvOption()
        opt.geomgroup[:] = False
        opt.geomgroup[0] = True
        opt.geomgroup[2] = True
        self._renderer.update_scene(self.backend.data, camera="iso_view", scene_option=opt)
        iso = self._renderer.render().copy()
        self._renderer.update_scene(self.backend.data, camera="top_view", scene_option=opt)
        top = self._renderer.render().copy()
        return np.concatenate([iso, top], axis=1)

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
