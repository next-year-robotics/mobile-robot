"""Unit tests for mini-fridge magnetic gasket physics, RL env, and Asymmetric PPO."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
import torch

from maknae_wbc.config import load_config
from maknae_wbc.envs.fridge_env import CURRICULUM_STAGES, MaknaeFridgeEnv
from maknae_wbc.rl.ppo import (
    AsymmetricActorCritic,
    NumpyActorPolicy,
    PPOHyperparams,
    ppo_update,
)
from maknae_wbc.sim.fridge_scene import (
    FRIDGE_HANDLE_LEVER_M,
    FridgeSceneOverrides,
    MuJoCoFridgeBackend,
)


def test_magnetic_gasket_breakaway_curve() -> None:
    cfg = load_config()
    ov = FridgeSceneOverrides(magnetic_seal_force_n=20.0, magnetic_seal_decay_rad=0.022)
    backend = MuJoCoFridgeBackend(cfg, overrides=ov)

    tau_closed = backend.compute_magnetic_gasket_torque_nm(0.0)
    tau_open5 = backend.compute_magnetic_gasket_torque_nm(math.radians(5.0))
    tau_open45 = backend.compute_magnetic_gasket_torque_nm(math.radians(45.0))

    assert tau_closed == pytest.approx(-20.0 * FRIDGE_HANDLE_LEVER_M, rel=1e-4)
    # After peeling 5 deg off the rubber gasket, magnetic force must drop sharply (<5% + bias)
    assert abs(tau_open5) < 0.06 * abs(tau_closed) + ov.hinge_closing_bias_nm + 1e-3
    assert tau_open45 == pytest.approx(-ov.hinge_closing_bias_nm, abs=1e-3)


@pytest.mark.parametrize("fridge_free", [False, True])
def test_fridge_env_asymmetric_obs_and_curriculum(fridge_free: bool) -> None:
    env = MaknaeFridgeEnv(curriculum_level=0, max_episode_steps=10, fridge_free=fridge_free)
    try:
        for lvl in range(len(CURRICULUM_STAGES)):
            assert env.set_curriculum_level(lvl) == lvl
        obs, info = env.reset(seed=7)
        assert obs.shape == (env.actor_obs_dim,)
        assert env.observation_space.contains(obs)
        assert info["critic_obs"].shape == (env.critic_obs_dim,)

        for _ in range(4):
            obs, rew, term, trunc, info = env.step(env.action_space.sample())
            assert env.observation_space.contains(obs)
            assert info["critic_obs"].shape == (env.critic_obs_dim,)
            assert math.isfinite(rew)
            if term or trunc:
                break
    finally:
        env.close()


def test_asymmetric_ppo_update_and_numpy_actor_export_parity(tmp_path: Path) -> None:
    torch.manual_seed(0)
    actor_dim, critic_dim, act_dim = 156, 174, 8
    model = AsymmetricActorCritic(actor_dim, critic_dim, act_dim)
    opt = torch.optim.Adam(model.parameters(), lr=3e-4)

    a_obs = torch.randn(32, actor_dim)
    c_obs = torch.randn(32, critic_dim)
    model.update_normalizers(a_obs, c_obs)
    with torch.no_grad():
        acts, logp, _, vals = model.get_action_and_value(a_obs, c_obs)
    adv = torch.randn(32)
    ret = vals + adv
    stats = ppo_update(model, opt, PPOHyperparams(update_epochs=2, num_minibatches=2), a_obs, c_obs, acts, logp, adv, ret, vals)
    assert math.isfinite(stats["pg_loss"])
    assert math.isfinite(stats["v_loss"])

    # Verify exported pure-NumPy RPi5 Actor matches PyTorch deterministic output tightly
    npz_path = model.export_numpy_actor(tmp_path / "actor_deploy.npz")
    np_actor = NumpyActorPolicy(npz_path)

    model.eval()
    test_obs = np.random.default_rng(1).normal(size=(5, actor_dim)).astype(np.float32)
    with torch.no_grad():
        pt_out = torch.clamp(model.act_mean(torch.from_numpy(test_obs)), -1.0, 1.0).numpy()
    np_out = np_actor(test_obs)
    np.testing.assert_allclose(np_out, pt_out, atol=1e-5, rtol=1e-4)


def test_reward_v2_no_farming_when_stalling_below_target() -> None:
    """Regression test for v1 reward-farming bug: parking at 79 deg must lose reward per step."""
    import mujoco

    env = MaknaeFridgeEnv(curriculum_level=0, max_episode_steps=250)
    try:
        env.reset(seed=0)
        # Place the door at 79 deg (3 deg shy of 82 deg target) after milestones are spent
        door_jid = int(mujoco.mj_name2id(env.backend.model, mujoco.mjtObj.mjOBJ_JOINT, "fridge_door_hinge"))
        qadr = int(env.backend.model.jnt_qposadr[door_jid])
        vadr = int(env.backend.model.jnt_dofadr[door_jid])
        env.backend.data.qpos[qadr] = math.radians(79.0)
        env.backend.data.qvel[vadr] = 0.0
        env._prev_door_rad = math.radians(79.0)
        env._cracked_bonus_given = True
        env._deg30_bonus_given = True
        env._deg60_bonus_given = True
        env._deg75_bonus_given = True

        # Zero action while parked near 79 deg must earn strictly negative step reward (no farming!)
        _, rew_stall, term_stall, _, _ = env.step(np.zeros(8, dtype=np.float32))
        assert not term_stall
        assert rew_stall < 0.0, f"Expected negative reward when stalling at 79 deg, got {rew_stall}"

        # Crossing 82 deg and holding 5 steps must trigger terminal success with a large dominant bonus
        total_finish_rew = 0.0
        terminated = False
        for _ in range(5):
            env.backend.data.qpos[qadr] = math.radians(84.0)
            env.backend.data.qvel[vadr] = 0.0
            _, rew, term, _, info = env.step(np.zeros(8, dtype=np.float32))
            total_finish_rew += rew
            if term:
                terminated = True
                assert info["is_success"] is True
                break
        assert terminated
        assert total_finish_rew > 80.0, f"Expected dominant terminal bonus (>80), got {total_finish_rew}"
    finally:
        env.close()
