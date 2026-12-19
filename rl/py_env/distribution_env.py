"""Vectorized distribution environment for the DSLAM RL training framework.

Follows the same design pattern as VecSVOEnv in the rl_vo codebase:
  - Extends SB3's VecEnv directly (not gym.Env) for N parallel instances
  - Python side: mock state transitions and reward computation
  - C++ side: optional local ORB-SLAM3 tracking and process metrics

The observation vector (obs_dim=12) contains:
    [vel_x, vel_y, vel_z,           estimated camera velocity
     acc_x, acc_y, acc_z,           estimated camera acceleration
     cpu_proc/100,                   DSLAM process CPU utilisation
     ram_proc/max_ram,               DSLAM process RAM utilisation
     latency/max_latency,            network latency (constant for MVP)
     kf_queue/max_queue,             keyframe queue depth
     worker_available,               {0,1} remote worker present
     tracking_state]                 normalized mock or native tracking state

Action: Discrete(2) — 0=local, 1=offload
"""

import os
import sys
import random
from typing import Any, Dict, List, Optional, Type

import numpy as np
from gymnasium import spaces
from stable_baselines3.common.vec_env import VecEnv
from stable_baselines3.common.vec_env.base_vec_env import (
    VecEnvIndices,
    VecEnvObs,
    VecEnvStepReturn,
)

from dataloader.base_loader import BaseSequenceLoader
# Tracking states
_TRACKING_INIT = 0
_TRACKING_OK   = 1
_TRACKING_LOST = 2

LOCAL   = 0
OFFLOAD = 1


class VecDistributionEnv(VecEnv):
    """Vectorized DSLAM distribution environment.

    Parameters
    ----------
    cfg:
        Hydra DictConfig (or plain dict) with keys under ``dslam`` and ``reward``.
    loaders:
        One ``BaseSequenceLoader`` per parallel environment.
    """

    render_mode = None

    def __init__(self, cfg, loaders: List[BaseSequenceLoader]):
        self._cfg = cfg
        self._n = len(loaders)
        if self._n == 0:
            raise ValueError("At least one sequence loader is required")
        self._loaders = loaders

        # --- spaces ---
        obs_dim = int(cfg.dslam.obs_dim)
        if obs_dim != 12:
            raise ValueError("The distribution observation requires obs_dim=12")
        obs_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(obs_dim,), dtype=np.float32
        )
        act_space = spaces.Discrete(2)

        super().__init__(num_envs=self._n,
                         observation_space=obs_space,
                         action_space=act_space)

        # DSLAM / environment parameters
        self._latency       = float(cfg.dslam.latency_ms)
        self._max_latency   = float(cfg.dslam.max_latency_ms)
        self._max_queue     = float(cfg.dslam.max_queue_len)
        self._max_ram       = float(cfg.dslam.max_ram_mb)
        self._worker_prob   = float(cfg.dslam.worker_available_prob)
        if self._max_latency <= 0 or self._max_ram <= 0:
            raise ValueError("max_latency_ms and max_ram_mb must be positive")

        # Reward weights
        self._lam_cpu      = float(cfg.reward.lambda_cpu)
        self._lam_lat      = float(cfg.reward.lambda_latency)
        self._lam_track    = float(cfg.reward.lambda_tracking)
        self._track_penalty = float(cfg.reward.tracking_loss_penalty)

        # Per-env mutable state
        self._cpu    = np.full(self._n, 0.6, dtype=np.float32)   # process CPU fraction
        self._ram    = np.full(self._n, 0.4, dtype=np.float32)   # RAM fraction
        self._queue  = np.zeros(self._n, dtype=np.float32)       # KF queue depth fraction
        self._worker = np.ones(self._n, dtype=np.float32)        # worker available flag
        self._tracking = np.full(self._n, _TRACKING_OK, dtype=np.int32)

        # C++ backend — initialise with SLAM paths from config
        self._cpp_env = None
        if cfg.slam.backend == "native":
            if not cfg.slam.get("allow_simulated_actions", False):
                raise NotImplementedError(
                    "The native backend does not apply offloading actions. "
                    "Set slam.allow_simulated_actions=true only for prototype tests."
                )
            build_path = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))),
                                      "orbslam3_lib", "build", "orbslam3_env")
            sys.path.append(build_path)
            import orbslam3_env
            self._cpp_env = orbslam3_env.ORBSLAM3VecEnv(
                str(cfg.slam.vocab_path), str(cfg.slam.config_path))
        elif cfg.slam.backend != "mock":
            raise ValueError(f"Unknown SLAM backend: {cfg.slam.backend}")

        # Data from last loader step (per env)
        self._last_obs_data: List[Optional[Dict]] = [None] * self._n
        self._cpp_observations = [None] * self._n

    # ------------------------------------------------------------------
    # VecEnv interface
    # ------------------------------------------------------------------

    def reset(self) -> VecEnvObs:
        for i in range(self._n):
            self._reset_one(i)

        return self._build_obs()

    def _reset_one(self, i: int) -> None:
        self._last_obs_data[i] = self._loaders[i].reset()
        self._tracking[i] = _TRACKING_OK
        self._cpu[i] = np.random.uniform(0.4, 0.7)
        self._ram[i] = np.random.uniform(0.2, 0.5)
        self._queue[i] = 0.0
        self._worker[i] = float(random.random() < self._worker_prob)
        if self._cpp_env is not None:
            self._cpp_env.env_reset_agent(i)
            self._cpp_observations[i] = self._cpp_env.get_observation_agent(i)

    def step_async(self, actions: np.ndarray) -> None:
        self._actions = actions.copy()

    def step_wait(self) -> VecEnvStepReturn:
        obs_list, rew_list, done_list, info_list = [], [], [], []

        for i, loader in enumerate(self._loaders):
            action = int(self._actions[i])

            # --- Local SLAM tracking, if enabled ---
            if self._cpp_env is not None:
                frame = self._last_obs_data[i]["frame"] if self._last_obs_data[i] else np.zeros((480, 752, 3), dtype=np.uint8)
                self._cpp_env.env_step_agent(i, action, frame,
                                             float(self._last_obs_data[i]["timestamp"]))
                self._cpp_observations[i] = self._cpp_env.get_observation_agent(i)

            # --- Mock state update ---
            self._update_state(i, action)

            # --- Reward ---
            worker_available = bool(self._worker[i])
            reward = self._compute_reward(i, action)
            self._worker[i] = float(random.random() < self._worker_prob)

            # --- Load next frame ---
            self._last_obs_data[i] = loader.step()
            done = loader.done
            terminal_obs = self._build_single_obs(i)
            tracking_state = int(self._tracking[i])
            if self._cpp_env is not None:
                tracking_value = float(self._cpp_observations[i][0])
                tracking_state = (_TRACKING_OK if 0.55 <= tracking_value <= 0.65 else
                                  _TRACKING_LOST if tracking_value > 0.65 else _TRACKING_INIT)
            info = {"tracking_state": tracking_state,
                    "worker_available": worker_available, "action": action}
            if done:
                info["terminal_observation"] = terminal_obs
                self._reset_one(i)
            obs_list.append(self._build_single_obs(i) if done else terminal_obs)
            rew_list.append(reward)
            done_list.append(done)
            info_list.append(info)

        obs = np.stack(obs_list, axis=0)
        rews = np.array(rew_list, dtype=np.float32)
        dones = np.array(done_list, dtype=bool)
        return obs, rews, dones, info_list

    def close(self) -> None:
        self._cpp_env = None
        for loader in self._loaders:
            loader.close()

    def seed(self, seed: Optional[int] = None) -> List[Optional[int]]:
        if seed is not None:
            np.random.seed(seed)
            random.seed(seed)
        return [seed] * self._n

    def env_is_wrapped(self, wrapper_class: Type, indices: VecEnvIndices = None) -> List[bool]:
        return [False for _ in self._get_indices(indices)]

    def env_method(self, method_name: str, *method_args,
                   indices: VecEnvIndices = None, **method_kwargs) -> List[Any]:
        return [getattr(self._loaders[i], method_name)(*method_args, **method_kwargs)
                for i in self._get_indices(indices)]

    def get_attr(self, attr_name: str, indices: VecEnvIndices = None) -> List[Any]:
        return [getattr(self._loaders[i], attr_name, None) if attr_name == "render_mode"
                else getattr(self._loaders[i], attr_name)
                for i in self._get_indices(indices)]

    def set_attr(self, attr_name: str, value: Any, indices: VecEnvIndices = None) -> None:
        for i in self._get_indices(indices):
            setattr(self._loaders[i], attr_name, value)

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _update_state(self, env_idx: int, action: int) -> None:
        """Update per-env state. When C++ SLAM is active, only worker availability
        is mocked; CPU/RAM/tracking come from real SLAM metrics via getObservation()."""

        if self._cpp_env is not None:
            # Real SLAM provides CPU/RAM/tracking — skip mock updates for those
            return

        # --- Python mock dynamics (used when C++ is not available) ---
        noise = 0.05
        if action == LOCAL:
            self._cpu[env_idx] = np.clip(
                self._cpu[env_idx] + np.random.normal(0.0, noise) + 0.02, 0.0, 1.0
            )
        else:
            self._cpu[env_idx] = np.clip(
                self._cpu[env_idx] + np.random.normal(-0.05, noise), 0.0, 1.0
            )
        self._ram[env_idx] = np.clip(
            self._ram[env_idx] + np.random.normal(0.0, noise * 0.5), 0.0, 1.0
        )
        self._queue[env_idx] = np.clip(
            self._queue[env_idx] + np.random.normal(0.0, noise), 0.0, 1.0
        )
        if self._tracking[env_idx] == _TRACKING_OK:
            degrade_prob = 0.05 * self._cpu[env_idx]
            if random.random() < degrade_prob:
                self._tracking[env_idx] = _TRACKING_LOST
        elif self._tracking[env_idx] == _TRACKING_LOST:
            if random.random() < 0.3:
                self._tracking[env_idx] = _TRACKING_OK

    def _compute_reward(self, env_idx: int, action: int) -> float:
        worker_available = bool(self._worker[env_idx])

        if action == OFFLOAD and not worker_available:
            return self._track_penalty

        # CPU usage: real value from C++ when available, mock otherwise
        if self._cpp_env is not None:
            cpp = self._cpp_observations[env_idx]
            cpu_usage    = float(cpp[2])
            tracking_val = float(cpp[0])  # already normalised [0,1]
            # OK=2 → norm≈0.6; RECENTLY_LOST=3 → norm≈0.8; LOST=4 → norm=1.0
            tracking_ok = 0.55 <= tracking_val <= 0.65
        else:
            cpu_usage   = float(self._cpu[env_idx])
            tracking_ok = (self._tracking[env_idx] == _TRACKING_OK)

        if action == LOCAL:
            resource_cost = self._lam_cpu * cpu_usage
            latency_cost  = 0.0
        else:
            resource_cost = self._lam_cpu * 0.1   # LM/LC offloaded → local CPU much lower
            latency_cost  = self._lam_lat * (self._latency / self._max_latency)

        tracking_bonus = self._lam_track * (1.0 if tracking_ok else -1.0)
        return float(-resource_cost - latency_cost + tracking_bonus)

    def _build_obs(self) -> np.ndarray:
        return np.stack([self._build_single_obs(i) for i in range(self._n)], axis=0)

    def _build_single_obs(self, env_idx: int) -> np.ndarray:
        # Use real SLAM metrics from C++ when available; fall back to Python mock.
        if self._cpp_env is not None:
            cpp = self._cpp_observations[env_idx]
            velocity = cpp[4:7]
            acceleration = cpp[7:10]
            tracking_val = float(cpp[0])
            queue_val    = float(cpp[1])
            cpu_val      = float(cpp[2])
            ram_val      = float(cpp[3]) * 4096.0 / self._max_ram
        else:
            velocity = np.zeros(3, dtype=np.float32)
            acceleration = np.zeros(3, dtype=np.float32)
            tracking_val = float(self._tracking[env_idx]) / 2.0
            queue_val    = float(self._queue[env_idx])
            cpu_val      = float(self._cpu[env_idx])
            ram_val      = float(self._ram[env_idx])

        obs = np.array([
            velocity[0], velocity[1], velocity[2],
            acceleration[0], acceleration[1], acceleration[2],
            cpu_val,
            ram_val,
            self._latency / self._max_latency,
            queue_val,
            float(self._worker[env_idx]),
            tracking_val,
        ], dtype=np.float32)

        return obs
