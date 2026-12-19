"""Optional integration test for distributed bag playback."""

import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time
import unittest


_REQUIRED = ("RL_TEST_ROS_BAG", "RL_TEST_VOCAB", "RL_TEST_CONFIG")


@unittest.skipUnless(
    all(os.environ.get(key) for key in _REQUIRED),
    "Set RL_TEST_ROS_BAG, RL_TEST_VOCAB and RL_TEST_CONFIG to run this test.",
)
class RosbagIntegrationTest(unittest.TestCase):
    def _run_bag(self, output, max_frames):
        runner = Path(__file__).resolve().parents[1] / "run_rosbag.py"
        result = subprocess.run(
            [
                sys.executable, str(runner),
                "--bag", os.environ["RL_TEST_ROS_BAG"],
                "--vocabulary", os.environ["RL_TEST_VOCAB"],
                "--settings", os.environ["RL_TEST_CONFIG"],
                "--dataset", "EuRoC",
                "--output-dir", str(output),
                "--max-frames", str(max_frames),
                "--startup-timeout", "240",
                "--shutdown-timeout", "120",
            ],
            capture_output=True, text=True,
        )
        if result.returncode:
            logs = []
            for role in ("TR", "LM", "LC"):
                path = output / "episode-000" / f"{role}.log"
                if path.exists():
                    text = path.read_text(encoding="utf-8")
                    logs.append(f"{role}: {text[-4000:]}")
            self.fail(f"Playback failed: {result.stderr}\n" + "\n".join(logs))

    def _assert_worker_rejects(self, message, topic, subscriber_count, text):
        from ament_index_python.packages import get_package_prefix
        import rclpy

        from play_rosbag import FramePlayer
        from run_rosbag import SlamProcesses

        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        player = FramePlayer(worker_timeout=3.0)
        self.addCleanup(player.destroy_node)
        publisher = player.create_publisher(type(message), topic, 10)
        executable = Path(get_package_prefix("orbslam3")) / "lib/orbslam3/mono"
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            for role in ("TR", "LM", "LC", "stats"):
                (output / "monocular" / role).mkdir(parents=True, exist_ok=True)
            processes = SlamProcesses(
                executable, os.environ["RL_TEST_VOCAB"],
                os.environ["RL_TEST_CONFIG"], output, "EuRoC")
            try:
                processes.start()
                player.wait_ready(240.0)
                deadline = time.monotonic() + 10.0
                while publisher.get_subscription_count() < subscriber_count:
                    if time.monotonic() >= deadline:
                        self.fail("Subscribers did not connect")
                    rclpy.spin_once(player, timeout_sec=0.1)
                publisher.publish(message)
                worker = processes._processes["LM"]
                self.assertNotEqual(worker.wait(timeout=30.0), 0)
                self.assertIn(text,
                              (output / "LM.log").read_text(encoding="utf-8"))
                with self.assertRaises((RuntimeError, TimeoutError)):
                    player.confirm_workers()
            finally:
                try:
                    processes.stop(120.0)
                except RuntimeError as error:
                    expected = [
                        f"{role} exited with status "
                        f"{processes._processes[role].returncode}; "
                        f"see {output / f'{role}.log'}"
                        for role in ("LM", "LC")
                        if processes._processes[role].returncode not in (None, 0)
                    ]
                    if not expected or str(error) != "; ".join(expected):
                        logs = []
                        for role in ("TR", "LM", "LC"):
                            path = output / f"{role}.log"
                            if path.exists():
                                logs.append(
                                    f"{role}: "
                                    f"{path.read_text(encoding='utf-8')[-5000:]}")
                        self.fail(f"{error}\n" + "\n".join(logs))

    def test_non_active_map_reset_stops_worker(self):
        from orbslam3_interfaces.msg import ResetActiveMap

        reset = ResetActiveMap()
        reset.system_id = "TR"
        reset.map_id = 2**63 - 1
        reset.epoch = 1
        reset.phase = ResetActiveMap.PHASE_PREPARE
        self._assert_worker_rejects(
            reset, "/Map/Reset/Active", 3,
            "Reset requested for a non-active map")

    def test_remote_reset_epochs_and_stale_keyframes(self):
        from ament_index_python.packages import get_package_prefix
        import rclpy

        from orbslam3_interfaces.msg import KeyFrame, ResetActiveMap
        from orbslam3_interfaces.msg import ResetActiveMapAck
        from play_rosbag import FramePlayer
        from run_rosbag import SlamProcesses

        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        player = FramePlayer(worker_timeout=10.0)
        self.addCleanup(player.destroy_node)
        reset_publisher = player.create_publisher(
            ResetActiveMap, "/Map/Reset/Active", 10)
        keyframe_publisher = player.create_publisher(
            KeyFrame, "/KeyFrame/LocalMapping", 10)
        acknowledgements = set()
        player.create_subscription(
            ResetActiveMapAck, "/Map/Reset/Active/Ack",
            lambda msg: acknowledgements.add(
                (msg.epoch, msg.phase, msg.module_id)), 10)
        executable = Path(get_package_prefix("orbslam3")) / "lib/orbslam3/mono"

        def wait_for(predicate, timeout):
            deadline = time.monotonic() + timeout
            while not predicate():
                processes.check_health()
                if time.monotonic() >= deadline:
                    self.fail(f"Timed out; acknowledgements: {acknowledgements}")
                rclpy.spin_once(player, timeout_sec=0.1)

        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            for role in ("TR", "LM", "LC", "stats"):
                (output / "monocular" / role).mkdir(parents=True, exist_ok=True)
            processes = SlamProcesses(
                executable, os.environ["RL_TEST_VOCAB"],
                os.environ["RL_TEST_CONFIG"], output, "EuRoC")
            try:
                processes.start()
                player.wait_ready(240.0)
                wait_for(lambda: reset_publisher.get_subscription_count() == 3
                         and keyframe_publisher.get_subscription_count() == 1
                         and player.count_publishers(
                             "/Map/Reset/Active/Ack") == 3, 10.0)
                reset = ResetActiveMap()
                reset.system_id = "TR"
                reset.map_id = 0
                for epoch in (1, 2):
                    reset.epoch = epoch
                    for phase, ack_phase in (
                            (ResetActiveMap.PHASE_PREPARE,
                             ResetActiveMapAck.PHASE_READY),
                            (ResetActiveMap.PHASE_COMMIT,
                             ResetActiveMapAck.PHASE_COMMITTED)):
                        reset.phase = phase
                        reset_publisher.publish(reset)
                        wait_for(
                            lambda: all((epoch, ack_phase, role) in
                                        acknowledgements for role in (2, 3)),
                            30.0)
                        acknowledgements.difference_update(
                            (epoch, ack_phase, role) for role in (2, 3))
                        reset_publisher.publish(reset)
                        wait_for(
                            lambda: all((epoch, ack_phase, role) in
                                        acknowledgements for role in (2, 3)),
                            30.0)

                stale = KeyFrame()
                stale.system_id = "TR"
                stale.reset_epoch = 1
                stale.mn_id = 1
                stale.mn_target = 2
                stale.from_module_id = 1
                stale.mp_map_id = 2**64 - 1
                stale.mb_process_data = True
                keyframe_publisher.publish(stale)
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline:
                    processes.check_health()
                    rclpy.spin_once(player, timeout_sec=0.1)
            finally:
                processes.stop(120.0)

    def test_unmatched_keyframe_map_stops_worker(self):
        from orbslam3_interfaces.msg import KeyFrame

        keyframe = KeyFrame()
        keyframe.system_id = "TR"
        keyframe.mn_id = 1
        keyframe.mn_target = 2
        keyframe.from_module_id = 1
        keyframe.mp_map_id = 2**64 - 1
        keyframe.mb_process_data = True
        self._assert_worker_rejects(
            keyframe, "/KeyFrame/LocalMapping", 1,
            "Incoming keyframe map ID does not match")

    def test_live_playback_with_repeated_resets(self):
        from ament_index_python.packages import get_package_prefix
        import rclpy
        from rclpy.serialization import deserialize_message
        import rosbag2_py
        from sensor_msgs.msg import Image

        from orbslam3_interfaces.msg import ResetActiveMap, ResetActiveMapAck
        from play_rosbag import FramePlayer
        from run_rosbag import SlamProcesses

        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        acknowledgements = set()
        observed_epochs = set()
        executable = Path(get_package_prefix("orbslam3")) / "lib/orbslam3/mono"
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            for role in ("TR", "LM", "LC", "stats"):
                (output / "monocular" / role).mkdir(parents=True, exist_ok=True)
            processes = SlamProcesses(
                executable, os.environ["RL_TEST_VOCAB"],
                os.environ["RL_TEST_CONFIG"], output, "EuRoC")
            player = FramePlayer(check_health=processes.check_health,
                                 worker_timeout=10.0)
            self.addCleanup(player.destroy_node)
            reset_publisher = player.create_publisher(
                ResetActiveMap, "/Map/Reset/Active", 10)
            player.create_subscription(
                ResetActiveMapAck, "/Map/Reset/Active/Ack",
                lambda msg: acknowledgements.add(
                    (msg.epoch, msg.phase, msg.module_id)), 10)
            player.create_subscription(
                ResetActiveMap, "/Map/Reset/Active",
                lambda msg: observed_epochs.add(msg.epoch), 10)
            reader = rosbag2_py.SequentialReader()
            reader.open(
                rosbag2_py.StorageOptions(
                    uri=os.environ["RL_TEST_ROS_BAG"], storage_id="sqlite3"),
                rosbag2_py.ConverterOptions(
                    input_serialization_format="cdr",
                    output_serialization_format="cdr"))
            reader.set_filter(rosbag2_py.StorageFilter(
                topics=["/cam0/image_raw"]))
            failure = None
            try:
                processes.start()
                player.wait_ready(240.0)
                player._wait(
                    lambda: reset_publisher.get_subscription_count() == 4,
                    10.0, "reset subscribers")
                next_frame = time.monotonic()
                for index in range(450):
                    player.wait_until(next_frame)
                    next_frame = time.monotonic() + 0.05
                    self.assertTrue(reader.has_next())
                    _, raw, _ = reader.read_next()
                    player.send_frame(deserialize_message(raw, Image), 90.0)
                    if index not in (249, 349):
                        continue
                    for _ in range(10):
                        rclpy.spin_once(player, timeout_sec=0.01)
                    epoch = max(observed_epochs, default=0) + 1
                    reset = ResetActiveMap()
                    reset.system_id = "reset_test"
                    reset.map_id = 0
                    reset.epoch = epoch
                    for phase, ack_phase in (
                            (ResetActiveMap.PHASE_PREPARE,
                             ResetActiveMapAck.PHASE_READY),
                            (ResetActiveMap.PHASE_COMMIT,
                             ResetActiveMapAck.PHASE_COMMITTED)):
                        reset.phase = phase
                        reset_publisher.publish(reset)
                        player._wait(
                            lambda: all((epoch, ack_phase, role) in
                                        acknowledgements for role in (1, 2, 3)),
                            30.0, "reset acknowledgements")
                player.confirm_workers()
            except (RuntimeError, TimeoutError) as error:
                logs = []
                for role in ("TR", "LM", "LC"):
                    log = (output / f"{role}.log").read_text(encoding="utf-8")
                    logs.append(f"{role}: {log[-5000:]}")
                failure = (f"{error}; acknowledgements: {acknowledgements}\n"
                           + "\n".join(logs))
            finally:
                try:
                    processes.stop(120.0)
                except RuntimeError as error:
                    failure = f"{failure or ''}\nShutdown: {error}"
            if failure:
                self.fail(failure)
            for role in ("TR", "LM", "LC"):
                log = (output / f"{role}.log").read_text(encoding="utf-8")
                self.assertGreaterEqual(log.count("Active map Reseting"), 2,
                                        f"{role} reset count")
            lm_log = (output / "LM.log").read_text(encoding="utf-8")
            match = re.search(r"Local Maps published: (\d+)", lm_log)
            self.assertIsNotNone(match)
            self.assertGreater(int(match.group(1)), 0)

    def test_map_processing_is_timed(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "output"
            self._run_bag(output, 1000)
            episode = output / "episode-000"
            with (episode / "frames.jsonl").open(encoding="utf-8") as file:
                records = [json.loads(line) for line in file]
            self.assertEqual(len(records), 1000)
            timestamps = [record["image_timestamp_ns"] for record in records]
            self.assertTrue(all(a < b for a, b in zip(timestamps, timestamps[1:])))

            for role, metric in (("LM", "published"), ("TR", "received"),
                                 ("LC", "received")):
                log = (episode / f"{role}.log").read_text(encoding="utf-8")
                match = re.search(rf"Local Maps {metric}: (\d+)", log)
                self.assertIsNotNone(match, f"{role} has no map count")
                self.assertGreater(int(match.group(1)), 0, f"{role} map count")
            place_recognition = (
                episode / "monocular/LC/PR_Stats-LC.txt"
            ).read_text(encoding="utf-8").splitlines()
            self.assertTrue(any(line and not line.startswith("#")
                                for line in place_recognition))

    def test_worker_loss_stops_the_player(self):
        from ament_index_python.packages import get_package_prefix
        import rclpy

        from play_rosbag import FramePlayer
        from run_rosbag import SlamProcesses

        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        player = FramePlayer(worker_timeout=3.0)
        self.addCleanup(player.destroy_node)
        executable = Path(get_package_prefix("orbslam3")) / "lib/orbslam3/mono"
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            for role in ("TR", "LM", "LC", "stats"):
                (output / "monocular" / role).mkdir(parents=True, exist_ok=True)
            processes = SlamProcesses(
                executable, os.environ["RL_TEST_VOCAB"],
                os.environ["RL_TEST_CONFIG"], output, "EuRoC")
            killed = False
            try:
                processes.start()
                player.wait_ready(240.0)
                worker = processes._processes["LM"]
                worker.kill()
                killed = True
                worker.wait(timeout=10)
                with self.assertRaises((RuntimeError, TimeoutError)):
                    player.confirm_workers()
            finally:
                try:
                    processes.stop(120.0)
                except RuntimeError as error:
                    if not killed or str(error) != (
                            f"LM exited with status {-signal.SIGKILL}; "
                            f"see {output / 'LM.log'}"):
                        raise


if __name__ == "__main__":
    unittest.main()
