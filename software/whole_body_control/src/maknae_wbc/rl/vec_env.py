"""Fast multi-process batched vectorized env (num_workers x envs_per_worker).

Eliminates Gymnasium AsyncVectorEnv per-step Python dict pickling overhead and
matches Slurm CPU core count 1-to-1 (e.g., 8 workers x 4 envs = 32 parallel envs)
for 3-5x higher MuJoCo CPU rollout throughput on Seraph.
"""
from __future__ import annotations

import multiprocessing as mp
from typing import Any

import numpy as np

from maknae_wbc.envs.fridge_env import MaknaeFridgeEnv


def _batched_worker(
    conn: Any,
    n_sub: int,
    curriculum_level: int,
    max_episode_steps: int,
    seed: int,
    fridge_free: bool,
) -> None:
    envs = [
        MaknaeFridgeEnv(
            curriculum_level=curriculum_level,
            max_episode_steps=max_episode_steps,
            fridge_free=fridge_free,
        )
        for _ in range(n_sub)
    ]
    actor_dim = envs[0].actor_obs_dim
    critic_dim = envs[0].critic_obs_dim

    obs_arr = np.empty((n_sub, actor_dim), dtype=np.float32)
    cobs_arr = np.empty((n_sub, critic_dim), dtype=np.float32)
    fin_cobs_arr = np.empty((n_sub, critic_dim), dtype=np.float32)
    rew_arr = np.empty((n_sub,), dtype=np.float32)
    term_arr = np.empty((n_sub,), dtype=np.bool_)
    trunc_arr = np.empty((n_sub,), dtype=np.bool_)
    succ_arr = np.empty((n_sub,), dtype=np.bool_)
    deg_arr = np.empty((n_sub,), dtype=np.float32)
    tau_arr = np.empty((n_sub,), dtype=np.float32)

    try:
        while True:
            cmd, payload = conn.recv()
            if cmd == "reset":
                base_seed = int(payload) if payload is not None else seed
                for i, env in enumerate(envs):
                    o, info = env.reset(seed=base_seed + i * 997)
                    obs_arr[i] = o
                    cobs_arr[i] = info["critic_obs"]
                conn.send((obs_arr.copy(), cobs_arr.copy()))
            elif cmd == "step":
                actions = payload
                for i, env in enumerate(envs):
                    o, r, tm, tr, info = env.step(actions[i])
                    rew_arr[i] = r
                    term_arr[i] = tm
                    trunc_arr[i] = tr
                    if tm or tr:
                        fin_cobs_arr[i] = info["critic_obs"]
                        succ_arr[i] = bool(info.get("is_success", False))
                        deg_arr[i] = float(info.get("max_door_angle_deg", 0.0))
                        tau_arr[i] = float(info.get("peak_arm_torque_ratio", 0.0))
                        o2, info2 = env.reset()
                        obs_arr[i] = o2
                        cobs_arr[i] = info2["critic_obs"]
                    else:
                        obs_arr[i] = o
                        cobs_arr[i] = info["critic_obs"]
                conn.send(
                    (
                        obs_arr.copy(),
                        cobs_arr.copy(),
                        rew_arr.copy(),
                        term_arr.copy(),
                        trunc_arr.copy(),
                        fin_cobs_arr.copy(),
                        succ_arr.copy(),
                        deg_arr.copy(),
                        tau_arr.copy(),
                    )
                )
            elif cmd == "set_level":
                lvl = int(payload)
                for env in envs:
                    env.set_curriculum_level(lvl)
                conn.send(lvl)
            elif cmd == "close":
                break
    finally:
        for env in envs:
            env.close()
        conn.close()


class BatchedFridgeVecEnv:
    """High-throughput batched multi-process MuJoCo vectorized environment."""

    def __init__(
        self,
        num_workers: int,
        envs_per_worker: int,
        curriculum_level: int = 0,
        max_episode_steps: int = 250,
        seed: int = 42,
        fridge_free: bool = False,
    ) -> None:
        self.num_workers = int(num_workers)
        self.envs_per_worker = int(envs_per_worker)
        self.num_envs = self.num_workers * self.envs_per_worker

        ctx = mp.get_context("spawn")
        self._conns = []
        self._procs = []
        for w in range(self.num_workers):
            parent_conn, child_conn = ctx.Pipe()
            p = ctx.Process(
                target=_batched_worker,
                args=(
                    child_conn,
                    self.envs_per_worker,
                    curriculum_level,
                    max_episode_steps,
                    seed + w * 10007,
                    fridge_free,
                ),
                daemon=True,
            )
            p.start()
            child_conn.close()
            self._conns.append(parent_conn)
            self._procs.append(p)

    def reset(self, seed: int = 42) -> tuple[np.ndarray, np.ndarray]:
        for w, conn in enumerate(self._conns):
            conn.send(("reset", seed + w * 10007))
        obs_list, cobs_list = [], []
        for conn in self._conns:
            o, c = conn.recv()
            obs_list.append(o)
            cobs_list.append(c)
        return np.concatenate(obs_list, axis=0), np.concatenate(cobs_list, axis=0)

    def step(
        self, actions: np.ndarray
    ) -> tuple[
        np.ndarray,
        np.ndarray,
        np.ndarray,
        np.ndarray,
        np.ndarray,
        np.ndarray,
        np.ndarray,
        np.ndarray,
        np.ndarray,
    ]:
        chunks = np.asarray(actions, dtype=np.float32).reshape(self.num_workers, self.envs_per_worker, -1)
        for w, conn in enumerate(self._conns):
            conn.send(("step", chunks[w]))
        results = [conn.recv() for conn in self._conns]
        return tuple(np.concatenate([r[k] for r in results], axis=0) for k in range(9))  # type: ignore[return-value]

    def set_curriculum_level(self, level: int) -> None:
        for conn in self._conns:
            conn.send(("set_level", int(level)))
        for conn in self._conns:
            conn.recv()

    def close(self) -> None:
        for conn in self._conns:
            try:
                conn.send(("close", None))
            except Exception:  # noqa: BLE001
                pass
        for p in self._procs:
            p.join(timeout=5.0)
            if p.is_alive():
                p.terminate()
