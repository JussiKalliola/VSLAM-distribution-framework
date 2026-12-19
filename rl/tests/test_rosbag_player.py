"""ROS 2 tests for the frame player."""

import json
import os
import tempfile
import threading
import time
import unittest
from pathlib import Path

RUN_ROS_TESTS = os.environ.get("RL_TEST_ROS") == "1"

if RUN_ROS_TESTS:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.serialization import serialize_message
    import rosbag2_py
    from sensor_msgs.msg import Image
    from std_msgs.msg import Int32, String

    from orbslam3_interfaces.msg import RlFrameResult, RlWorkerStatus
    from play_rosbag import FramePlayer, play_bag


@unittest.skipUnless(RUN_ROS_TESTS, "Set RL_TEST_ROS=1 to run ROS 2 tests.")
class RosbagPlayerTest(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.peer = Node("rl_test_peer")
        self.player = FramePlayer(worker_timeout=1.0)
        self.mode = "normal"
        self.received = []
        self.sent_at = []
        send_frame = self.player.send_frame

        def record_send(image, timeout):
            self.sent_at.append(time.monotonic())
            return send_frame(image, timeout)

        self.player.send_frame = record_send
        self.worker_instances = {worker: f"worker-{worker}" for worker in (1, 2, 3)}
        self.stale_probes = set()
        ready_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.ready_pub = self.peer.create_publisher(Int32, "/rl/ready", ready_qos)
        self.result_pub = self.peer.create_publisher(
            RlFrameResult, "/rl/frame_result", 10)
        self.status_pubs = {
            worker: self.peer.create_publisher(
                RlWorkerStatus, "/rl/worker_status", 10)
            for worker in (1, 2, 3)
        }
        self.status_timer = self.peer.create_timer(0.05, self._publish_status)
        self.probe_subs = [
            self.peer.create_subscription(
                String, "/rl/status_probe",
                self._probe_callback(worker), 10)
            for worker in (1, 2, 3)
        ]
        self.image_sub = self.peer.create_subscription(
            Image, "/camera", self._on_image, 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.peer)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()
        self.addCleanup(self._close)
        for worker in (1, 2, 3):
            msg = Int32()
            msg.data = worker
            self.ready_pub.publish(msg)
        self.player.wait_ready(10.0)

    def _publish_status(self):
        for worker in (1, 2, 3):
            self._send_status(worker, "")

    def _on_probe(self, probe, worker):
        probe_id = "stale" if worker in self.stale_probes else probe.data
        self._send_status(worker, probe_id)

    def _probe_callback(self, worker):
        def callback(probe):
            self._on_probe(probe, worker)
        return callback

    def _send_status(self, worker, probe_id):
        instance = self.worker_instances.get(worker)
        if instance is None:
            return
        msg = RlWorkerStatus()
        msg.module_id = worker
        msg.instance_id = instance
        msg.probe_id = probe_id
        self.status_pubs[worker].publish(msg)

    def _close(self):
        self.executor.shutdown()
        self.thread.join()
        self.player.destroy_node()
        self.peer.destroy_node()
        rclpy.shutdown()

    def _on_image(self, image):
        self.received.append(image.header.stamp.sec)
        if self.mode == "slow_first" and len(self.received) == 1:
            time.sleep(1.2)
        if self.mode == "drop":
            return
        if self.mode == "loss_after_first":
            if len(self.received) > 1:
                return
            del self.worker_instances[2]
        result = RlFrameResult()
        result.header = image.header
        if self.mode == "mismatch":
            result.header.stamp.sec += 1
        result.tracking_state = 2
        result.pose_valid = True
        result.camera_pose.position.x = float(image.header.stamp.sec)
        result.camera_pose.orientation.w = 1.0
        result.tracking_time_ms = 1.5
        self.result_pub.publish(result)

    @staticmethod
    def _image(second):
        image = Image()
        image.header.stamp.sec = second
        image.height = 1
        image.width = 1
        image.encoding = "mono8"
        image.step = 1
        image.data = [42]
        return image

    @classmethod
    def _write_bag(cls, directory, seconds=(1, 2)):
        bag = str(Path(directory) / "bag")
        writer = rosbag2_py.SequentialWriter()
        writer.open(
            rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
            rosbag2_py.ConverterOptions(
                input_serialization_format="cdr",
                output_serialization_format="cdr"),
        )
        writer.create_topic(rosbag2_py.TopicMetadata(
            name="/cam0/image_raw", type="sensor_msgs/msg/Image",
            serialization_format="cdr"))
        for second in seconds:
            writer.write("/cam0/image_raw",
                         serialize_message(cls._image(second)),
                         second * 1_000_000_000)
        del writer
        return bag

    def test_bag_playback_waits_for_each_tracking_result(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = self._write_bag(directory)
            output = Path(directory) / "results.jsonl"
            self.assertEqual(play_bag(self.player, bag, "/cam0/image_raw",
                                      output, 3.0), 2)
            records = [json.loads(line) for line in output.read_text().splitlines()]
            self.assertEqual(self.received, [1, 2])
            self.assertGreaterEqual(self.sent_at[1] - self.sent_at[0],
                                    0.9)
            self.assertEqual([r["image_timestamp_ns"] for r in records],
                             [1_000_000_000, 2_000_000_000])
            self.assertEqual(records[1]["camera_pose"]["position"], [2.0, 0.0, 0.0])
            self.assertEqual(records[1]["tracking_time_ms"], 1.5)

    def test_slow_tracking_does_not_cause_a_burst(self):
        self.mode = "slow_first"
        self.player._worker_timeout = 3.0
        with tempfile.TemporaryDirectory() as directory:
            bag = self._write_bag(directory, (1, 2, 3))
            output = Path(directory) / "results.jsonl"
            self.assertEqual(play_bag(self.player, bag, "/cam0/image_raw",
                                      output, 3.0), 3)
            self.assertGreaterEqual(self.sent_at[1] - self.sent_at[0],
                                    1.1)
            self.assertGreaterEqual(self.sent_at[2] - self.sent_at[1],
                                    0.9)

    def test_playback_rate_scales_the_interval(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = self._write_bag(directory, (1, 4))
            output = Path(directory) / "results.jsonl"
            self.assertEqual(play_bag(self.player, bag, "/cam0/image_raw",
                                      output, 3.0, playback_rate=3.0), 2)
            elapsed = self.sent_at[1] - self.sent_at[0]
            self.assertGreaterEqual(elapsed, 0.9)
            self.assertLess(elapsed, 2.5)

    def test_invalid_playback_rate_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = self._write_bag(directory)
            for rate in (0.0, -1.0, float("nan"), float("inf")):
                with self.assertRaisesRegex(ValueError, "Playback rate"):
                    play_bag(self.player, bag, "/cam0/image_raw",
                             Path(directory) / "results.jsonl", 3.0,
                             playback_rate=rate)

    def test_mismatched_result_is_an_error(self):
        self.mode = "mismatch"
        with self.assertRaisesRegex(RuntimeError, "Unexpected frame result"):
            self.player.send_frame(self._image(1), 3.0)

    def test_missing_result_times_out(self):
        self.mode = "drop"
        with self.assertRaises(TimeoutError):
            self.player.send_frame(self._image(1), 0.2)

    def test_worker_loss_aborts_playback(self):
        self.mode = "drop"
        del self.worker_instances[2]
        with self.assertRaisesRegex(RuntimeError, "worker 2 status timed out"):
            self.player.send_frame(self._image(1), 3.0)

    def test_worker_replacement_aborts_playback(self):
        self.mode = "drop"
        self.worker_instances[2] = "replacement"
        with self.assertRaisesRegex(RuntimeError, "worker 2 was replaced"):
            self.player.send_frame(self._image(1), 3.0)

    def test_completion_requires_fresh_worker_status(self):
        self.player.send_frame(self._image(1), 3.0)
        del self.worker_instances[3]
        with self.assertRaises((RuntimeError, TimeoutError)):
            self.player.confirm_workers()

    def test_completion_rejects_stale_probe_response(self):
        self.stale_probes.add(2)
        with self.assertRaises(TimeoutError):
            self.player.confirm_workers()

    def test_worker_loss_leaves_partial_output(self):
        self.mode = "loss_after_first"
        with tempfile.TemporaryDirectory() as directory:
            bag = self._write_bag(directory, (1, 5))
            partial = Path(directory) / "results.jsonl.partial"
            started = time.monotonic()
            with self.assertRaisesRegex(RuntimeError, "worker 2 status timed out"):
                play_bag(self.player, bag, "/cam0/image_raw", partial, 3.0)
            self.assertLess(time.monotonic() - started, 3.5)
            self.assertEqual(self.received, [1])
            records = [json.loads(line) for line in partial.read_text().splitlines()]
            self.assertEqual(len(records), 1)
            self.assertFalse((Path(directory) / "results.jsonl").exists())


if __name__ == "__main__":
    unittest.main()
