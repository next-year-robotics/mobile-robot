"""Asymmetric Actor-Critic PPO module with running normalization and NumPy RPi5 export."""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import torch
import torch.nn as nn
from torch.distributions import Normal


class RunningNormalizer(nn.Module):
    """Online Welford observation normalizer stored in module buffers (checkpoint-safe)."""

    def __init__(self, dim: int, clip: float = 10.0, eps: float = 1e-6) -> None:
        super().__init__()
        self.dim = int(dim)
        self.clip = float(clip)
        self.eps = float(eps)
        self.register_buffer("mean", torch.zeros(dim, dtype=torch.float32))
        self.register_buffer("var", torch.ones(dim, dtype=torch.float32))
        self.register_buffer("count", torch.tensor(1e-4, dtype=torch.float64))

    @torch.no_grad()
    def update(self, x: torch.Tensor) -> None:
        if x.numel() == 0:
            return
        flat = x.reshape(-1, self.dim).to(dtype=torch.float64)
        batch_count = float(flat.shape[0])
        batch_mean = flat.mean(dim=0)
        batch_var = flat.var(dim=0, unbiased=False)

        mean64 = self.mean.to(dtype=torch.float64)
        var64 = self.var.to(dtype=torch.float64)
        tot_count = float(self.count.item()) + batch_count
        delta = batch_mean - mean64
        new_mean = mean64 + delta * (batch_count / tot_count)
        m_a = var64 * float(self.count.item())
        m_b = batch_var * batch_count
        m2 = m_a + m_b + (delta ** 2) * (float(self.count.item()) * batch_count / tot_count)
        new_var = m2 / tot_count

        self.mean.copy_(new_mean.to(dtype=torch.float32))
        self.var.copy_(torch.clamp(new_var, min=self.eps).to(dtype=torch.float32))
        self.count.fill_(tot_count)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        normed = (x - self.mean) / torch.sqrt(self.var + self.eps)
        return torch.clamp(normed, -self.clip, self.clip)


def _ortho_linear(in_dim: int, out_dim: int, gain: float) -> nn.Linear:
    layer = nn.Linear(in_dim, out_dim)
    nn.init.orthogonal_(layer.weight, gain=gain)
    nn.init.constant_(layer.bias, 0.0)
    return layer


def _build_mlp(in_dim: int, hidden: tuple[int, ...], out_dim: int, out_gain: float) -> nn.Sequential:
    layers: list[nn.Module] = []
    cur = in_dim
    for h in hidden:
        layers.append(_ortho_linear(cur, h, gain=math.sqrt(2.0)))
        layers.append(nn.LayerNorm(h))
        layers.append(nn.ELU())
        cur = h
    layers.append(_ortho_linear(cur, out_dim, gain=out_gain))
    return nn.Sequential(*layers)


class AsymmetricActorCritic(nn.Module):
    """Asymmetric Actor-Critic for Sim2Real mobile manipulation.

    - Actor sees only real-robot-available observations (stacked proprioception + noisy vision).
    - Critic sees Actor obs + privileged simulation state (exact door angle, gasket seal,
      contact wrench, wheel friction) during training only.
    """

    def __init__(
        self,
        actor_obs_dim: int,
        critic_obs_dim: int,
        act_dim: int,
        actor_hidden: tuple[int, ...] = (256, 256, 128),
        critic_hidden: tuple[int, ...] = (256, 256, 128),
        init_log_std: float = -0.35,
    ) -> None:
        super().__init__()
        self.actor_obs_dim = int(actor_obs_dim)
        self.critic_obs_dim = int(critic_obs_dim)
        self.act_dim = int(act_dim)
        self.actor_hidden = tuple(actor_hidden)
        self.critic_hidden = tuple(critic_hidden)

        self.actor_norm = RunningNormalizer(actor_obs_dim)
        self.critic_norm = RunningNormalizer(critic_obs_dim)
        self.actor = _build_mlp(actor_obs_dim, actor_hidden, act_dim, out_gain=0.01)
        self.critic = _build_mlp(critic_obs_dim, critic_hidden, 1, out_gain=1.0)
        self.log_std = nn.Parameter(torch.full((act_dim,), float(init_log_std), dtype=torch.float32))

    def update_normalizers(self, actor_obs: torch.Tensor, critic_obs: torch.Tensor) -> None:
        self.actor_norm.update(actor_obs)
        self.critic_norm.update(critic_obs)

    def act_mean(self, actor_obs: torch.Tensor) -> torch.Tensor:
        return self.actor(self.actor_norm(actor_obs))

    def get_value(self, critic_obs: torch.Tensor) -> torch.Tensor:
        return self.critic(self.critic_norm(critic_obs)).squeeze(-1)

    def get_action_and_value(
        self,
        actor_obs: torch.Tensor,
        critic_obs: torch.Tensor,
        action: torch.Tensor | None = None,
        deterministic: bool = False,
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        mean = self.act_mean(actor_obs)
        log_std = torch.clamp(self.log_std, -2.4, 0.5)
        std = torch.exp(log_std).expand_as(mean)
        dist = Normal(mean, std)
        if action is None:
            action = mean if deterministic else dist.rsample()
        log_prob = dist.log_prob(action).sum(dim=-1)
        entropy = dist.entropy().sum(dim=-1)
        value = self.get_value(critic_obs)
        return action, log_prob, entropy, value

    def export_numpy_actor(self, out_path: str | Path) -> Path:
        """Export lightweight Actor weights + normalizer stats (.npz) for RPi5 NumPy inference."""
        out = Path(out_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        arrays: dict[str, np.ndarray] = {
            "obs_mean": self.actor_norm.mean.detach().cpu().numpy(),
            "obs_var": self.actor_norm.var.detach().cpu().numpy(),
            "obs_clip": np.array([self.actor_norm.clip], dtype=np.float32),
            "obs_eps": np.array([self.actor_norm.eps], dtype=np.float32),
        }
        lin_idx = 0
        ln_idx = 0
        for mod in self.actor:
            if isinstance(mod, nn.Linear):
                arrays[f"lin_{lin_idx}_w"] = mod.weight.detach().cpu().numpy()
                arrays[f"lin_{lin_idx}_b"] = mod.bias.detach().cpu().numpy()
                lin_idx += 1
            elif isinstance(mod, nn.LayerNorm):
                arrays[f"ln_{ln_idx}_w"] = mod.weight.detach().cpu().numpy()
                arrays[f"ln_{ln_idx}_b"] = mod.bias.detach().cpu().numpy()
                ln_idx += 1
        arrays["num_linear"] = np.array([lin_idx], dtype=np.int32)
        np.savez(out, **arrays)
        return out


class NumpyActorPolicy:
    """Zero-PyTorch deterministic Actor inference for Raspberry Pi 5 deployment (<0.3 ms/tick)."""

    def __init__(self, npz_path: str | Path) -> None:
        d = np.load(npz_path)
        self.obs_mean = d["obs_mean"].astype(np.float32)
        self.obs_std = np.sqrt(d["obs_var"].astype(np.float32) + float(d["obs_eps"][0]))
        self.obs_clip = float(d["obs_clip"][0])
        self.num_linear = int(d["num_linear"][0])
        self.weights = [d[f"lin_{i}_w"].astype(np.float32) for i in range(self.num_linear)]
        self.biases = [d[f"lin_{i}_b"].astype(np.float32) for i in range(self.num_linear)]
        self.ln_w = [d[f"ln_{i}_w"].astype(np.float32) for i in range(self.num_linear - 1)]
        self.ln_b = [d[f"ln_{i}_b"].astype(np.float32) for i in range(self.num_linear - 1)]

    def __call__(self, actor_obs: np.ndarray) -> np.ndarray:
        x = np.clip((actor_obs.astype(np.float32) - self.obs_mean) / self.obs_std, -self.obs_clip, self.obs_clip)
        for i in range(self.num_linear - 1):
            x = x @ self.weights[i].T + self.biases[i]
            mu = x.mean(axis=-1, keepdims=True)
            var = x.var(axis=-1, keepdims=True)
            x = ((x - mu) / np.sqrt(var + 1e-5)) * self.ln_w[i] + self.ln_b[i]
            # ELU activation
            x = np.where(x > 0.0, x, np.exp(x) - 1.0)
        out = x @ self.weights[-1].T + self.biases[-1]
        return np.clip(out, -1.0, 1.0)


@dataclass
class PPOHyperparams:
    learning_rate: float = 3e-4
    min_lr: float = 3e-5
    max_lr: float = 1e-3
    desired_kl: float = 0.015
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip_coef: float = 0.20
    vf_coef: float = 0.50
    ent_coef: float = 0.004
    max_grad_norm: float = 0.50
    update_epochs: int = 5
    num_minibatches: int = 4


def ppo_update(
    model: AsymmetricActorCritic,
    optimizer: torch.optim.Optimizer,
    hp: PPOHyperparams,
    actor_obs: torch.Tensor,
    critic_obs: torch.Tensor,
    actions: torch.Tensor,
    logprobs: torch.Tensor,
    advantages: torch.Tensor,
    returns: torch.Tensor,
    values: torch.Tensor,
) -> dict[str, float]:
    """Perform clipped PPO epochs with KL-adaptive learning rate (RSL-RL style)."""
    batch_size = actor_obs.shape[0]
    minibatch_size = max(1, batch_size // hp.num_minibatches)
    adv_norm = (advantages - advantages.mean()) / (advantages.std() + 1e-8)

    pg_losses: list[float] = []
    v_losses: list[float] = []
    entropies: list[float] = []
    approx_kls: list[float] = []
    clipfracs: list[float] = []

    for _ in range(hp.update_epochs):
        perm = torch.randperm(batch_size, device=actor_obs.device)
        for start in range(0, batch_size, minibatch_size):
            mb = perm[start : start + minibatch_size]
            _, new_logprob, entropy, new_val = model.get_action_and_value(
                actor_obs[mb], critic_obs[mb], actions[mb]
            )
            logratio = new_logprob - logprobs[mb]
            ratio = torch.exp(logratio)

            with torch.no_grad():
                approx_kl = float(((ratio - 1.0) - logratio).mean().item())
                clipfrac = float(((ratio - 1.0).abs() > hp.clip_coef).float().mean().item())
                approx_kls.append(approx_kl)
                clipfracs.append(clipfrac)

            mb_adv = adv_norm[mb]
            pg1 = -mb_adv * ratio
            pg2 = -mb_adv * torch.clamp(ratio, 1.0 - hp.clip_coef, 1.0 + hp.clip_coef)
            pg_loss = torch.max(pg1, pg2).mean()

            # Clipped value loss
            v_unclipped = (new_val - returns[mb]) ** 2
            v_clipped = values[mb] + torch.clamp(new_val - values[mb], -hp.clip_coef, hp.clip_coef)
            v_loss = 0.5 * torch.max(v_unclipped, (v_clipped - returns[mb]) ** 2).mean()

            ent_loss = entropy.mean()
            loss = pg_loss + hp.vf_coef * v_loss - hp.ent_coef * ent_loss

            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(), hp.max_grad_norm)
            optimizer.step()

            pg_losses.append(float(pg_loss.item()))
            v_losses.append(float(v_loss.item()))
            entropies.append(float(ent_loss.item()))

    mean_kl = float(np.mean(approx_kls)) if approx_kls else 0.0
    # RSL-RL adaptive learning rate schedule
    cur_lr = float(optimizer.param_groups[0]["lr"])
    if hp.desired_kl > 0.0:
        if mean_kl > 2.0 * hp.desired_kl:
            cur_lr = max(hp.min_lr, cur_lr / 1.5)
        elif 0.0 < mean_kl < 0.5 * hp.desired_kl:
            cur_lr = min(hp.max_lr, cur_lr * 1.2)
        for pg in optimizer.param_groups:
            pg["lr"] = cur_lr

    return {
        "pg_loss": float(np.mean(pg_losses)),
        "v_loss": float(np.mean(v_losses)),
        "entropy": float(np.mean(entropies)),
        "approx_kl": mean_kl,
        "clipfrac": float(np.mean(clipfracs)),
        "lr": cur_lr,
        "std_mean": float(torch.exp(torch.clamp(model.log_std, -2.4, 0.5)).mean().item()),
    }
