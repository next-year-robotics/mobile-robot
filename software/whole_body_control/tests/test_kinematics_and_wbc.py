"""Unit tests for Maknae whole-body kinematics, QP controller, and Gymnasium env."""
from __future__ import annotations

import math

import numpy as np
import pytest

from maknae_wbc.config import load_config
from maknae_wbc.controllers.wbc_qp import WholeBodyQPController, WholeBodyTarget
from maknae_wbc.envs.drawer_env import MaknaeDrawerEnv
from maknae_wbc.interfaces.ros2_backend import twist_to_wheel_radps
from maknae_wbc.interfaces.types import WholeBodyState
from maknae_wbc.model.kinematics import WholeBodyKinematics, rotation_error_world


def test_twist_to_wheel_radps_preserves_curvature_on_saturation() -> None:
    r, sep, wmax = 0.05, 0.264, 15.2
    wl, wr = twist_to_wheel_radps(0.80, 2.0, r, sep, wmax)
    assert max(abs(wl), abs(wr)) == pytest.approx(wmax, rel=1e-6)
    # Unclamped ratio must be preserved
    wl_raw = (0.80 - 0.5 * sep * 2.0) / r
    wr_raw = (0.80 + 0.5 * sep * 2.0) / r
    assert (wl / wr) == pytest.approx(wl_raw / wr_raw, rel=1e-6)
    # NaN / Inf safely return zero
    assert twist_to_wheel_radps(float("nan"), 0.5, r, sep, wmax) == (0.0, 0.0)


@pytest.mark.parametrize(
    ("yaw", "arm_q"),
    [
        (0.0, [0.0, 0.4, -0.5, 0.1, 0.0]),
        (0.75, [0.3, 0.6, -0.7, -0.2, 0.5]),
        (-1.2, [-0.4, -0.3, 0.8, -0.3, -0.8]),
    ],
)
def test_nonholonomic_whole_body_jacobian_matches_finite_difference(
    yaw: float, arm_q: list[float]
) -> None:
    cfg = load_config()
    kin = WholeBodyKinematics(cfg.robot)
    base_xy = np.array([0.45, -0.20], dtype=np.float64)
    q = np.asarray(arm_q, dtype=np.float64)

    kin.update(base_xy, yaw, q)
    p0, r0 = kin.grasp_pose()
    j_analytic = kin.whole_body_jacobian()
    assert j_analytic.shape == (6, 7)

    eps = 1e-6
    j_fd = np.zeros((6, 7), dtype=np.float64)
    for col in range(7):
        xy_p, yaw_p, q_p = base_xy.copy(), yaw, q.copy()
        if col == 0:
            xy_p[0] += math.cos(yaw) * eps
            xy_p[1] += math.sin(yaw) * eps
        elif col == 1:
            yaw_p += eps
        else:
            q_p[col - 2] += eps
        kin.update(xy_p, yaw_p, q_p)
        p1, r1 = kin.grasp_pose()
        j_fd[0:3, col] = (p1 - p0) / eps
        j_fd[3:6, col] = rotation_error_world(r0, r1) / eps

    np.testing.assert_allclose(j_analytic, j_fd, atol=2e-5, rtol=1e-4)


def test_wbc_qp_respects_velocity_wheel_and_base_lock_constraints() -> None:
    cfg = load_config()
    kin = WholeBodyKinematics(cfg.robot)
    wbc = WholeBodyQPController(cfg, kin)

    state = WholeBodyState(
        timestamp_s=0.0,
        base_pos_xy=np.array([0.3, 0.0]),
        base_yaw=0.0,
        base_vel_vx=0.0,
        base_vel_wz=0.0,
        wheel_pos_rad=np.zeros(2),
        wheel_vel_radps=np.zeros(2),
        wheel_torque_nm=np.zeros(2),
        arm_q=np.asarray(cfg.robot.arm_home_q, dtype=np.float64),
        arm_dq=np.zeros(5),
        arm_torque_nm=np.zeros(5),
        gripper_q=cfg.robot.gripper_open_q,
        gripper_dq=0.0,
        gripper_torque_nm=0.0,
    )
    wbc.reset(state)

    # Aggressive far-away target to trigger constraint clipping
    target = WholeBodyTarget(
        ee_pos_world=np.array([2.5, 1.0, 0.6]),
        ee_rot_world=np.eye(3),
        gripper_q_target=cfg.robot.gripper_open_q,
        lock_base=False,
    )
    cmd = wbc.compute(state, target)
    assert abs(cmd.base_vx_mps) <= cfg.robot.max_base_vx_mps + 1e-6
    assert abs(cmd.base_wz_radps) <= cfg.robot.max_base_wz_radps + 1e-6
    half_l = 0.5 * cfg.robot.wheel_separation_m
    assert abs(cmd.base_vx_mps - half_l * cmd.base_wz_radps) <= cfg.robot.max_wheel_speed_mps + 1e-5
    assert abs(cmd.base_vx_mps + half_l * cmd.base_wz_radps) <= cfg.robot.max_wheel_speed_mps + 1e-5
    assert np.all(cmd.arm_q_target >= kin.arm_lower_limits - 1e-6)
    assert np.all(cmd.arm_q_target <= kin.arm_upper_limits + 1e-6)

    # Base-locked mode must output strictly zero base velocity
    locked_target = WholeBodyTarget(
        ee_pos_world=np.array([2.5, 1.0, 0.6]),
        ee_rot_world=np.eye(3),
        gripper_q_target=cfg.robot.gripper_open_q,
        lock_base=True,
    )
    cmd_locked = wbc.compute(state, locked_target)
    assert abs(cmd_locked.base_vx_mps) < 1e-6
    assert abs(cmd_locked.base_wz_radps) < 1e-6


@pytest.mark.parametrize("action_mode", ["wbc_residual", "direct_velocity"])
def test_gymnasium_drawer_env_smoke(action_mode: str) -> None:
    env = MaknaeDrawerEnv(action_mode=action_mode, randomize=True, max_episode_steps=15)
    try:
        obs, info = env.reset(seed=42)
        assert env.observation_space.contains(obs)
        assert "drawer_open_m" in info
        for _ in range(5):
            action = env.action_space.sample()
            obs, reward, terminated, truncated, info = env.step(action)
            assert env.observation_space.contains(obs)
            assert math.isfinite(reward)
            if terminated or truncated:
                break
    finally:
        env.close()
