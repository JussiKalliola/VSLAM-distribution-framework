import random
import numpy as np
import torch
from omegaconf import DictConfig


def set_seed(seed: int) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)


def build_policy_kwargs(cfg: DictConfig) -> dict:
    activation_map = {"tanh": torch.nn.Tanh, "relu": torch.nn.ReLU}
    activation_fn = activation_map[cfg.agent.activation_fn]
    return dict(
        net_arch=dict(
            pi=list(cfg.agent.net_arch.pi),
            vf=list(cfg.agent.net_arch.vf),
        ),
        activation_fn=activation_fn,
    )
