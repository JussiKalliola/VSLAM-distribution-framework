#!/usr/bin/env python3
"""RL training entry point for the DSLAM distribution policy.

Training pipeline (per PDF project description, Figure 4/5):
    I iterations × (T timesteps rollout + policy update) × N parallel envs
    Experience tuples: (s_t, a_t, s_{t+1}, r_t)

Architecture mirrors rl_vo: Hydra config, SB3 PPO, VecNormalize, WandB.

Usage:
    # Default (uses config/config.yaml)
    python train.py

    # Override individual params
    python train.py total_timesteps=2000 n_envs=2 wandb_logging=false

    # Quick smoke-test
    python train.py dataset_name=Mock slam.backend=mock \
        total_timesteps=500 n_envs=2 wandb_logging=false \
        agent.n_steps=50 agent.batch_size=100
"""

import os
import sys

from preload import preload_pangolin

preload_pangolin()

import logging
from datetime import datetime
from typing import List

import hydra
import numpy as np
import torch
from omegaconf import DictConfig, OmegaConf
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import VecNormalize
from stable_baselines3.common.callbacks import (
    CallbackList,
    CheckpointCallback,
    EvalCallback,
)

# Make sure repo root is on the path when called from inside /root/rl
_REPO_ROOT = os.path.dirname(os.path.realpath(__file__))
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from py_env.distribution_env import VecDistributionEnv
from dataloader.euroc_loader import EuRoCLoader
from dataloader.tum_loader import TUMLoader
from dataloader.mock_loader import MockLoader
from dataloader.euroc_bag_loader import EuRoCBagLoader
from dataloader.tum_bag_loader import TUMBagLoader
from policies.mlp_policy import MlpDistributionPolicy
from utils import set_seed, build_policy_kwargs
from utils.callbacks import WandbCallback, TrainMetricsCallback

log = logging.getLogger(__name__)


def _make_loaders(cfg: DictConfig, sequences: List[str], dataset_dir: str):
    """Return one loader per env (sequences cycled across n_envs).

    Select Mock explicitly to smoke-test without a dataset.
    """
    import os
    if cfg.dataset_name != "Mock" and not os.path.isdir(dataset_dir):
        raise FileNotFoundError(f"Dataset directory not found: {dataset_dir}")
    if cfg.dataset_name != "Mock" and not sequences:
        raise ValueError("At least one dataset sequence is required")

    loaders = []
    for i in range(cfg.n_envs):
        if cfg.dataset_name == "Mock":
            loaders.append(MockLoader(n_frames=cfg.agent.n_steps * 2, seed=cfg.seed + i))
        elif cfg.dataset_name == "TUM":
            seq = sequences[i % len(sequences)]
            loaders.append(TUMLoader(dataset_dir, [seq]))
        elif cfg.dataset_name == "EuRoC_bag":
            seq = sequences[i % len(sequences)]
            loaders.append(EuRoCBagLoader(dataset_dir, [seq]))
        elif cfg.dataset_name == "TUM_bag":
            seq = sequences[i % len(sequences)]
            loaders.append(TUMBagLoader(dataset_dir, [seq]))
        elif cfg.dataset_name == "EuRoC":
            seq = sequences[i % len(sequences)]
            loaders.append(EuRoCLoader(dataset_dir, [seq]))
        else:
            raise ValueError(f"Unknown dataset: {cfg.dataset_name}")
    return loaders


def _make_env(cfg: DictConfig, sequences: List[str], dataset_dir: str) -> VecDistributionEnv:
    loaders = _make_loaders(cfg, sequences, dataset_dir)
    return VecDistributionEnv(cfg, loaders)


@hydra.main(config_path="config", config_name="config", version_base=None)
def main(cfg: DictConfig) -> None:
    set_seed(cfg.seed)

    # --- Logging directory ---
    tag = cfg.wandb_tag or "run"
    log_dir = os.path.join(
        cfg.log_path,
        datetime.now().strftime("%b%d_%H-%M-%S") + "_" + tag,
    )
    os.makedirs(log_dir, exist_ok=True)
    checkpoint_dir = os.path.join(log_dir, "checkpoints")
    os.makedirs(checkpoint_dir, exist_ok=True)

    # Save resolved config
    with open(os.path.join(log_dir, "config.yaml"), "w") as f:
        f.write(OmegaConf.to_yaml(cfg))

    # --- WandB ---
    if cfg.wandb_logging:
        import wandb
        wandb.init(
            project="dslam-rl",
            name=tag,
            group=cfg.wandb_group,
            config=OmegaConf.to_container(cfg, resolve=True),
            dir=log_dir,
        )

    # --- Environments ---
    train_seqs = list(cfg.train_sequences)
    val_seqs   = list(cfg.val_sequences)

    env = _make_env(cfg, train_seqs, cfg.dataset_dir)
    env = VecNormalize(env, norm_obs=True, norm_reward=True, clip_obs=10.0)

    val_env = _make_env(cfg, val_seqs, cfg.val_dataset_dir)
    val_env = VecNormalize(val_env, norm_obs=True, norm_reward=False,
                           training=False, clip_obs=10.0)

    # --- Device ---
    device = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
    log.info("Training on device: %s", device)

    # --- Model ---
    policy_kwargs = build_policy_kwargs(cfg)
    model = PPO(
        policy=MlpDistributionPolicy,
        env=env,
        policy_kwargs=policy_kwargs,
        n_steps=cfg.agent.n_steps,
        n_epochs=cfg.agent.n_epochs,
        batch_size=cfg.agent.batch_size,
        gamma=cfg.agent.gamma,
        gae_lambda=cfg.agent.gae_lambda,
        learning_rate=cfg.agent.learning_rate,
        clip_range=cfg.agent.clip_range,
        ent_coef=cfg.agent.ent_coef,
        vf_coef=cfg.agent.vf_coef,
        max_grad_norm=cfg.agent.max_grad_norm,
        tensorboard_log=log_dir,
        verbose=1,
        seed=cfg.seed,
        device=device,
    )

    # --- Callbacks ---
    callbacks = CallbackList([
        WandbCallback(),
        TrainMetricsCallback(),
        EvalCallback(
            val_env,
            best_model_save_path=checkpoint_dir,
            log_path=log_dir,
            eval_freq=cfg.agent.n_steps * cfg.val_interval,
            n_eval_episodes=len(val_seqs),
            deterministic=True,
            render=False,
        ),
        CheckpointCallback(
            save_freq=cfg.agent.n_steps * 20,
            save_path=checkpoint_dir,
            name_prefix="distribution_policy",
            save_vecnormalize=True,
        ),
    ])

    # --- Train ---
    log.info(
        "Starting training: total_timesteps=%d, n_envs=%d, n_steps=%d",
        cfg.total_timesteps, cfg.n_envs, cfg.agent.n_steps,
    )
    model.learn(total_timesteps=cfg.total_timesteps, callback=callbacks)

    # --- Save final model and normalisation stats ---
    final_model_path = os.path.join(log_dir, "final_model")
    model.save(final_model_path)
    env.save(os.path.join(log_dir, "vec_normalize.pkl"))
    log.info("Saved final model to %s", final_model_path)

    env.close()
    val_env.close()


if __name__ == "__main__":
    main()
