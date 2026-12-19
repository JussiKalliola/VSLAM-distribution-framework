"""Training callbacks for SB3 PPO: WandB logging and checkpointing."""

import os
from typing import Any, Dict, Optional
import numpy as np
from stable_baselines3.common.callbacks import BaseCallback


class WandbCallback(BaseCallback):
    """Logs SB3 training metrics to Weights & Biases each policy update."""

    def __init__(self, verbose: int = 0):
        super().__init__(verbose)
        self._step = 0

    def _on_step(self) -> bool:
        return True

    def _on_rollout_end(self) -> None:
        import wandb
        if wandb.run is None:
            return

        logs: Dict[str, Any] = {}

        # Episode stats from the monitor wrappers (if present)
        if len(self.model.ep_info_buffer) > 0:
            logs["train/ep_rew_mean"] = np.mean(
                [ep["r"] for ep in self.model.ep_info_buffer]
            )
            logs["train/ep_len_mean"] = np.mean(
                [ep["l"] for ep in self.model.ep_info_buffer]
            )

        # Action distribution: fraction of offload (action=1) decisions
        if hasattr(self.model, "rollout_buffer"):
            actions = self.model.rollout_buffer.actions.flatten()
            logs["train/offload_rate"] = float(np.mean(actions == 1))

        logs["train/timesteps"] = self.num_timesteps
        wandb.log(logs, step=self.num_timesteps)

    def _on_training_end(self) -> None:
        pass


class TrainMetricsCallback(BaseCallback):
    """Logs SB3 policy update metrics (loss, KL, etc.) to WandB."""

    def __init__(self, verbose: int = 0):
        super().__init__(verbose)

    def _on_step(self) -> bool:
        return True

    def _on_rollout_end(self) -> None:
        pass

    def _on_training_end(self) -> None:
        pass

    def _on_training_start(self) -> None:
        pass

    def update_locals(self, locals_: Dict[str, Any]) -> None:
        super().update_locals(locals_)

        import wandb
        if wandb.run is None:
            return

        keys = [
            "loss", "policy_gradient_loss", "value_loss",
            "entropy_loss", "approx_kl", "clip_fraction",
        ]
        log_dict = {
            f"train/{k}": float(locals_[k])
            for k in keys
            if k in locals_
        }
        if log_dict:
            wandb.log(log_dict, step=self.num_timesteps)
