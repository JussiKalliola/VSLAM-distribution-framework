#!/usr/bin/env python3
"""Evaluation script for the DSLAM distribution policy.

Mirrors rl_vo's play.py: loads a trained checkpoint, runs it on held-out
sequences, and reports key metrics.

Usage:
    python play.py --checkpoint logs/run_X/checkpoints/best_model.zip \
                   --vec_normalize logs/run_X/vec_normalize.pkl \
                   --dataset EuRoC \
                   --sequences MH_04 V1_03 \
                   --dataset_dir /root/datasets/EuRoC
"""

import argparse
import json
import os
import sys
from typing import List

from preload import preload_pangolin

preload_pangolin()

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import VecNormalize

_REPO_ROOT = os.path.dirname(os.path.realpath(__file__))
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from py_env.distribution_env import VecDistributionEnv
from dataloader.euroc_loader import EuRoCLoader
from dataloader.tum_loader import TUMLoader
from dataloader.euroc_bag_loader import EuRoCBagLoader
from dataloader.tum_bag_loader import TUMBagLoader
from policies.mlp_policy import MlpDistributionPolicy


def _make_env(args: argparse.Namespace, sequences: List[str]) -> VecDistributionEnv:
    # Build a minimal config-like namespace understood by VecDistributionEnv
    from omegaconf import OmegaConf
    cfg = OmegaConf.create({
        "n_envs": 1,
        "slam": {
            "backend": args.backend,
            "allow_simulated_actions": args.allow_simulated_actions,
            "vocab_path": args.vocab_path,
            "config_path": args.config_path,
        },
        "dslam": {
            "latency_ms": args.latency_ms,
            "max_latency_ms": 200.0,
            "worker_available_prob": args.worker_prob,
            "max_queue_len": 20,
            "max_ram_mb": 4096.0,
            "obs_dim": 12,
        },
        "reward": {
            "lambda_cpu": 0.3,
            "lambda_latency": 0.3,
            "lambda_tracking": 0.4,
            "tracking_loss_penalty": -2.0,
        },
    })

    loaders = []
    loader_types = {"EuRoC": EuRoCLoader, "TUM": TUMLoader,
                    "EuRoC_bag": EuRoCBagLoader, "TUM_bag": TUMBagLoader}
    for seq in sequences:
        loaders.append(loader_types[args.dataset](args.dataset_dir, [seq]))

    return VecDistributionEnv(cfg, loaders)


def evaluate(args: argparse.Namespace) -> None:
    sequences = args.sequences
    model = None

    all_rewards: List[float] = []
    all_lengths: List[int] = []
    all_offload_rates: List[float] = []

    for seq in sequences:
        # Reload env for each sequence
        single_env = _make_env(args, [seq])
        if args.vec_normalize:
            single_env = VecNormalize.load(args.vec_normalize, single_env)
            single_env.training = False
            single_env.norm_reward = False

        if model is None:
            model = PPO.load(args.checkpoint, env=single_env, device="cpu")
            print(f"Loaded checkpoint: {args.checkpoint}")
        else:
            model.set_env(single_env)

        obs = single_env.reset()
        ep_reward = 0.0
        ep_length = 0
        offload_actions = 0
        done = False

        while not done:
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, terminated, info = single_env.step(action)
            ep_reward  += float(reward[0])
            ep_length  += 1
            offload_actions += int(action[0] == 1)
            done = bool(terminated[0])

        offload_rate = offload_actions / max(ep_length, 1)
        print(
            f"  {seq:>10} | reward={ep_reward:+.2f} | "
            f"length={ep_length} | offload_rate={offload_rate:.2%}"
        )
        all_rewards.append(ep_reward)
        all_lengths.append(ep_length)
        all_offload_rates.append(offload_rate)
        single_env.close()

    results = {
        "checkpoint": args.checkpoint,
        "dataset": args.dataset,
        "sequences": sequences,
        "mean_reward": float(np.mean(all_rewards)),
        "std_reward": float(np.std(all_rewards)),
        "mean_length": float(np.mean(all_lengths)),
        "mean_offload_rate": float(np.mean(all_offload_rates)),
        "per_sequence": {
            seq: {"reward": r, "length": l, "offload_rate": o}
            for seq, r, l, o in zip(
                sequences, all_rewards, all_lengths, all_offload_rates
            )
        },
    }

    print("\n--- Summary ---")
    print(f"  Mean reward     : {results['mean_reward']:+.3f} ± {results['std_reward']:.3f}")
    print(f"  Mean length     : {results['mean_length']:.1f} frames")
    print(f"  Mean offload %  : {results['mean_offload_rate']:.1%}")

    if args.output:
        out_path = args.output
    else:
        ckpt_dir = os.path.dirname(args.checkpoint)
        out_path = os.path.join(ckpt_dir, "eval_results.json")

    with open(out_path, "w") as f:
        json.dump(results, f, indent=2)
    print(f"\nResults saved to: {out_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate DSLAM distribution policy")
    parser.add_argument("--checkpoint", required=True,
                        help="Path to .zip checkpoint from SB3 PPO")
    parser.add_argument("--vec_normalize", default=None,
                        help="Path to VecNormalize .pkl file (optional)")
    parser.add_argument("--dataset", default="EuRoC",
                        choices=["EuRoC", "TUM", "EuRoC_bag", "TUM_bag"])
    parser.add_argument("--dataset_dir", default="/root/datasets/EuRoC",
                        help="Root directory of the dataset")
    parser.add_argument("--sequences", nargs="+", default=["MH_04", "V1_03"],
                        help="Sequence names to evaluate on")
    parser.add_argument("--latency_ms", type=float, default=20.0,
                        help="Constant network latency in ms (MVP parameter)")
    parser.add_argument("--worker_prob", type=float, default=0.8,
                        help="Probability remote worker is available")
    parser.add_argument("--backend", choices=["native", "mock"], default="native")
    parser.add_argument("--allow-simulated-actions", action="store_true",
                        help="Allow simulated offloading actions with native SLAM")
    parser.add_argument("--vocab_path", default="/root/ORB_SLAM3-dev/Vocabulary/ORBvoc.txt")
    parser.add_argument("--config_path", default="/root/ORB_SLAM3-dev/Examples/Monocular/EuRoC.yaml")
    parser.add_argument("--output", default=None,
                        help="Path for JSON results file")
    args = parser.parse_args()
    evaluate(args)


if __name__ == "__main__":
    main()
