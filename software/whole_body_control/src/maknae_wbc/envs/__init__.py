"""RL-ready Gymnasium environments for Maknae whole-body control."""

from maknae_wbc.envs.drawer_env import MaknaeDrawerEnv
from maknae_wbc.envs.fridge_env import CURRICULUM_STAGES, MaknaeFridgeEnv

__all__ = ["CURRICULUM_STAGES", "MaknaeDrawerEnv", "MaknaeFridgeEnv"]
