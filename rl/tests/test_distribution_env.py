import sys
import types
import unittest
from unittest.mock import patch

import numpy as np
from omegaconf import OmegaConf

from dataloader.mock_loader import MockLoader
from py_env.distribution_env import VecDistributionEnv


def config(backend="mock"):
    return OmegaConf.create({
        "slam": {"backend": backend, "vocab_path": "voc", "config_path": "config"},
        "dslam": {"obs_dim": 12, "latency_ms": 20, "max_latency_ms": 200,
                  "max_queue_len": 20, "max_ram_mb": 4096,
                  "worker_available_prob": 1.0},
        "reward": {"lambda_cpu": 0.3, "lambda_latency": 0.3,
                   "lambda_tracking": 0.4, "tracking_loss_penalty": -2.0},
    })


class DistributionEnvTests(unittest.TestCase):
    def test_episodes_reset_independently_and_keep_terminal_observation(self):
        env = VecDistributionEnv(config(), [
            MockLoader(n_frames=1, img_h=2, img_w=2, seed=1),
            MockLoader(n_frames=3, img_h=2, img_w=2, seed=2),
        ])
        self.addCleanup(env.close)
        self.assertEqual(env.reset().shape, (2, 12))
        obs, _, done, info = env.step(np.array([0, 0]))
        np.testing.assert_array_equal(done, [True, False])
        self.assertEqual(obs.shape, (2, 12))
        self.assertEqual(info[0]["terminal_observation"].shape, (12,))
        self.assertNotIn("terminal_observation", info[1])
        _, _, done, _ = env.step(np.array([0, 0]))
        np.testing.assert_array_equal(done, [True, False])
        _, _, done, _ = env.step(np.array([0, 0]))
        np.testing.assert_array_equal(done, [True, True])

    def test_native_observation_sampled_once_per_step_and_uses_frame_timestamp(self):
        class FakeNative:
            def __init__(self, *_):
                self.samples = 0
                self.timestamps = []

            def env_reset_agent(self, agent_id):
                pass

            def env_step_agent(self, agent_id, action, frame, timestamp):
                self.timestamps.append(timestamp)

            def get_observation_agent(self, agent_id):
                self.samples += 1
                return [0.6, 0.0, 0.7, 0.4, 1, 2, 3, 4, 5, 6]

        with patch.dict(sys.modules, {"orbslam3_env": types.SimpleNamespace(
                ORBSLAM3VecEnv=FakeNative)}):
            cfg = config("native")
            cfg.slam.allow_simulated_actions = True
            cfg.dslam.max_ram_mb = 2048
            env = VecDistributionEnv(cfg, [
                MockLoader(n_frames=3, img_h=2, img_w=2, seed=1)])
            self.addCleanup(env.close)
            env.reset()
            native = env._cpp_env
            samples = native.samples
            obs, _, done, info = env.step(np.array([0]))
            self.assertFalse(done[0])
            self.assertEqual(native.samples, samples + 1)
            self.assertEqual(native.timestamps, [0.0])
            self.assertAlmostEqual(obs[0, 6], 0.7)
            self.assertAlmostEqual(obs[0, 7], 0.8)
            np.testing.assert_array_equal(obs[0, :6], [1, 2, 3, 4, 5, 6])
            self.assertEqual(info[0]["tracking_state"], 1)

    def test_actor_does_not_use_dataset_ground_truth_motion(self):
        env = VecDistributionEnv(config(), [
            MockLoader(n_frames=3, img_h=2, img_w=2, seed=1)])
        self.addCleanup(env.close)
        env.reset()
        env._last_obs_data[0]["velocity"] = np.array([10, 20, 30])
        env._last_obs_data[0]["acceleration"] = np.array([40, 50, 60])
        np.testing.assert_array_equal(env._build_single_obs(0)[:6], np.zeros(6))

    def test_invalid_backend_is_not_silently_mocked(self):
        with self.assertRaises(ValueError):
            VecDistributionEnv(config("invalid"), [MockLoader(n_frames=1)])

    def test_native_simulated_actions_require_explicit_opt_in(self):
        with self.assertRaisesRegex(NotImplementedError, "does not apply"):
            VecDistributionEnv(config("native"), [MockLoader(n_frames=1)])

    def test_worker_reward_uses_availability_seen_by_policy(self):
        cfg = config()
        cfg.dslam.worker_available_prob = 0.0
        env = VecDistributionEnv(cfg, [MockLoader(n_frames=3, img_h=2, img_w=2)])
        self.addCleanup(env.close)
        env.reset()
        env._worker[0] = 1.0
        _, reward, _, info = env.step(np.array([1]))
        self.assertTrue(info[0]["worker_available"])
        self.assertGreater(reward[0], cfg.reward.tracking_loss_penalty)

    def test_loader_iterator_does_not_repeat_last_frame(self):
        loader = MockLoader(n_frames=3, img_h=2, img_w=2)
        self.assertEqual(len(list(loader)), 3)


if __name__ == "__main__":
    unittest.main()
