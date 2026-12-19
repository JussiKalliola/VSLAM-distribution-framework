"""Optional integration test for local SLAM handoffs."""

import math
import os
import time
import unittest

from dataloader.euroc_bag_loader import EuRoCBagLoader


@unittest.skipUnless(
    all(os.environ.get(key) for key in
        ("RL_TEST_EUROC_DIR", "RL_TEST_VOCAB", "RL_TEST_CONFIG")),
    "Set RL_TEST_EUROC_DIR, RL_TEST_VOCAB and RL_TEST_CONFIG to run this test.",
)
class NativeLocalIntegrationTest(unittest.TestCase):
    def test_keyframes_reach_local_mapping_and_loop_closing_after_reset(self):
        import orbslam3_env

        loader = EuRoCBagLoader(os.environ["RL_TEST_EUROC_DIR"], ["MH_01"])
        self.addCleanup(loader.close)
        env = orbslam3_env.ORBSLAM3VecEnv(
            os.environ["RL_TEST_VOCAB"], os.environ["RL_TEST_CONFIG"])

        for episode in range(2):
            sample = loader.reset()
            if episode:
                env.env_reset_agent(0)
                self.assertEqual(env.get_observation_agent(0)[4:10], [0.0] * 6)
                env.env_step_agent(0, 0, sample["frame"], sample["timestamp"])
                sample = loader.step()
            before = env.get_handoff_counts_agent(0)
            saw_motion = False
            for _ in range(min(len(loader), 1000)):
                env.env_step_agent(0, 0, sample["frame"], sample["timestamp"])
                counts = env.get_handoff_counts_agent(0)
                motion = env.get_observation_agent(0)[4:10]
                self.assertTrue(all(math.isfinite(value) for value in motion))
                saw_motion |= any(value != 0.0 for value in motion[:3])
                if counts[0] > before[0] and counts[1] > before[1] and saw_motion:
                    break
                if loader.done:
                    break
                sample = loader.step()
                time.sleep(0.005)
            self.assertGreater(counts[0], before[0])
            self.assertGreater(counts[1], before[1])
            self.assertTrue(saw_motion)


if __name__ == "__main__":
    unittest.main()
