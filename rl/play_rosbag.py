#!/usr/bin/env python3
"""Play a ROS 2 image bag with one frame in flight.

The output contains tracking results. It does not contain policy transitions.
"""

import argparse
import json
import math
import os
import secrets
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, String

from orbslam3_interfaces.msg import RlFrameResult, RlWorkerStatus


def _stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _result_record(index, bag_timestamp_ns, result):
    """Make a JSON record with the camera pose in the SLAM world frame."""
    duration = float(result.tracking_time_ms)
    if not math.isfinite(duration) or duration < 0:
        raise ValueError("Invalid tracking duration")
    record = {
        "index": index,
        "bag_timestamp_ns": int(bag_timestamp_ns),
        "image_timestamp_ns": _stamp_ns(result.header.stamp),
        "camera_frame_id": result.header.frame_id,
        "tracking_state": int(result.tracking_state),
        "pose_valid": bool(result.pose_valid),
        "tracking_time_ms": duration,
        "camera_pose": None,
    }
    if result.pose_valid:
        pose = result.camera_pose
        values = [pose.position.x, pose.position.y, pose.position.z,
                  pose.orientation.x, pose.orientation.y, pose.orientation.z,
                  pose.orientation.w]
        if not all(math.isfinite(value) for value in values):
            raise ValueError("SLAM returned a non-finite camera pose")
        record["camera_pose"] = {
            "position": values[:3],
            "orientation_xyzw": values[3:],
        }
    return record


class FramePlayer(Node):
    """Send an image only after the previous image has a result."""

    def __init__(self, camera_topic="/camera", check_health=None,
                 worker_timeout=10.0):
        if not math.isfinite(worker_timeout) or worker_timeout <= 0:
            raise ValueError("Worker timeout must be positive and finite")
        super().__init__("rl_frame_player")
        self._ready = set()
        self._worker_timeout = worker_timeout
        self._worker_instances = {}
        self._worker_seen = {}
        self._probe_id = None
        self._probe_replies = set()
        self._monitor_workers = False
        self._pending_timestamp = None
        self._result = None
        self._error = None
        self._check_health = check_health
        ready_qos = QoSProfile(
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._ready_sub = self.create_subscription(
            Int32, "/rl/ready", self._on_ready, ready_qos)
        self._worker_sub = self.create_subscription(
            RlWorkerStatus, "/rl/worker_status", self._on_worker_status, 10)
        self._probe_pub = self.create_publisher(String, "/rl/status_probe", 10)
        self._result_sub = self.create_subscription(
            RlFrameResult, "/rl/frame_result", self._on_result, 10)
        self._image_pub = self.create_publisher(Image, camera_topic, 10)

    def _on_ready(self, msg):
        self._ready.add(msg.data)

    def _on_worker_status(self, msg):
        if msg.module_id not in (1, 2, 3) or not msg.instance_id:
            self._error = RuntimeError("Invalid SLAM worker status")
            return
        previous = self._worker_instances.get(msg.module_id)
        if previous is not None and previous != msg.instance_id:
            self._error = RuntimeError(
                f"SLAM worker {msg.module_id} was replaced or duplicated")
            return
        self._worker_instances[msg.module_id] = msg.instance_id
        self._worker_seen[msg.module_id] = time.monotonic()
        if self._probe_id is not None and msg.probe_id == self._probe_id:
            self._probe_replies.add(msg.module_id)

    def check_workers(self):
        """Fail if a required worker has not sent a recent status."""
        if self._error is not None:
            raise self._error
        if (self.count_publishers("/rl/worker_status") != 3 or
                self._probe_pub.get_subscription_count() != 3):
            raise RuntimeError("Expected three SLAM worker status endpoints")
        now = time.monotonic()
        for module_id in (1, 2, 3):
            last_seen = self._worker_seen.get(module_id)
            if last_seen is None or now - last_seen > self._worker_timeout:
                raise RuntimeError(f"SLAM worker {module_id} status timed out")

    def _on_result(self, msg):
        timestamp = _stamp_ns(msg.header.stamp)
        if self._pending_timestamp is None or timestamp != self._pending_timestamp:
            self._error = RuntimeError(
                f"Unexpected frame result timestamp {timestamp}; "
                f"expected {self._pending_timestamp}")
        elif self._result is not None:
            self._error = RuntimeError(f"Duplicate frame result for {timestamp}")
        else:
            self._result = msg

    def _wait(self, predicate, timeout, description, on_tick=None):
        deadline = time.monotonic() + timeout
        while True:
            if self._check_health is not None:
                self._check_health()
            if self._error is not None:
                raise self._error
            if self._monitor_workers:
                self.check_workers()
            if predicate():
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f"Timed out waiting for {description}")
            if not rclpy.ok():
                raise RuntimeError("ROS shut down while waiting for " + description)
            if on_tick is not None:
                on_tick()
            rclpy.spin_once(self, timeout_sec=min(remaining, 0.1))
    def wait_ready(self, timeout):
        self._wait(
            lambda: ({1, 2, 3} <= self._ready
                     and {1, 2, 3} <= self._worker_seen.keys()
                     and all(time.monotonic() - self._worker_seen[worker]
                             <= self._worker_timeout for worker in (1, 2, 3))
                     and self.count_publishers("/rl/worker_status") == 3
                     and self._probe_pub.get_subscription_count() == 3
                     and self._image_pub.get_subscription_count() == 1
                     and self.count_publishers("/rl/frame_result") == 1),
            timeout, "the three SLAM workers and the frame topics")
        self._monitor_workers = True

    def confirm_workers(self):
        """Check that each worker responds to a new status probe."""
        self.check_workers()
        self._probe_id = secrets.token_hex(16)
        self._probe_replies.clear()
        next_send = 0.0

        def send_probe():
            nonlocal next_send
            now = time.monotonic()
            if now >= next_send:
                msg = String()
                msg.data = self._probe_id
                self._probe_pub.publish(msg)
                next_send = now + 0.25

        try:
            self._wait(lambda: {1, 2, 3} <= self._probe_replies,
                       self._worker_timeout, "worker status probe replies",
                       on_tick=send_probe)
        finally:
            self._probe_id = None

    def send_frame(self, image, timeout):
        self.check_workers()
        self._pending_timestamp = _stamp_ns(image.header.stamp)
        self._result = None
        self._image_pub.publish(image)
        self._wait(lambda: self._result is not None, timeout,
                   f"frame {self._pending_timestamp}")
        result = self._result
        self._pending_timestamp = None
        self._result = None
        return result

    def wait_until(self, deadline):
        """Wait for a playback deadline while monitoring the workers."""
        self._wait(lambda: time.monotonic() >= deadline,
                   max(0.0, deadline - time.monotonic()) + 1.0,
                   "the next playback time")


def play_bag(player, bag_path, image_topic, output_path, frame_timeout,
             max_frames=None, playback_rate=1.0):
    """Play one bag and write one tracking record per processed image."""
    if not math.isfinite(playback_rate) or playback_rate <= 0:
        raise ValueError("Playback rate must be positive and finite")
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topics = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    if topics.get(image_topic) != "sensor_msgs/msg/Image":
        raise ValueError(f"{image_topic} is not a sensor_msgs/msg/Image topic")
    reader.set_filter(rosbag2_py.StorageFilter(topics=[image_topic]))

    count = 0
    previous_timestamp = None
    previous_send_time = None
    with Path(output_path).open("x", encoding="utf-8") as output:
        while reader.has_next() and (max_frames is None or count < max_frames):
            _, raw, bag_timestamp = reader.read_next()
            image = deserialize_message(raw, Image)
            timestamp = _stamp_ns(image.header.stamp)
            if previous_timestamp is not None and timestamp <= previous_timestamp:
                raise ValueError("Image header timestamps must increase")
            if previous_timestamp is not None:
                delay = (timestamp - previous_timestamp) / 1e9 / playback_rate
                if not math.isfinite(delay):
                    raise ValueError("Playback interval is too large")
                player.wait_until(previous_send_time + delay)
            previous_send_time = time.monotonic()
            result = player.send_frame(image, frame_timeout)
            record = _result_record(count, bag_timestamp, result)
            output.write(json.dumps(record, allow_nan=False) + "\n")
            previous_timestamp = timestamp
            count += 1
        if count == 0:
            raise ValueError(f"No images found on {image_topic}")
    return count


def main():
    parser = argparse.ArgumentParser(
        description="Play a bag and record real SLAM tracking results")
    parser.add_argument("--bag", required=True, help="ROS 2 SQLite bag directory")
    parser.add_argument("--output", required=True, help="New JSONL output file")
    parser.add_argument("--image-topic", default="/cam0/image_raw")
    parser.add_argument("--camera-topic", default="/camera")
    parser.add_argument("--startup-timeout", type=float, default=120.0)
    parser.add_argument("--frame-timeout", type=float, default=30.0)
    parser.add_argument("--worker-timeout", type=float, default=10.0)
    parser.add_argument("--playback-rate", type=float, default=1.0)
    parser.add_argument("--max-frames", type=int)
    args = parser.parse_args()
    if args.startup_timeout <= 0 or args.frame_timeout <= 0:
        parser.error("timeouts must be positive")
    if not math.isfinite(args.worker_timeout) or args.worker_timeout <= 0:
        parser.error("--worker-timeout must be positive and finite")
    if not math.isfinite(args.playback_rate) or args.playback_rate <= 0:
        parser.error("--playback-rate must be positive and finite")
    if args.max_frames is not None and args.max_frames <= 0:
        parser.error("--max-frames must be positive")
    output = Path(args.output)
    partial = output.with_name(output.name + ".partial")
    if output.exists() or partial.exists():
        raise FileExistsError(f"Output already exists: {output} or {partial}")

    rclpy.init()
    player = FramePlayer(args.camera_topic, worker_timeout=args.worker_timeout)
    try:
        player.wait_ready(args.startup_timeout)
        count = play_bag(player, args.bag, args.image_topic, partial,
                         args.frame_timeout, args.max_frames, args.playback_rate)
        player.confirm_workers()
        os.link(partial, output)
        partial.unlink()
        print(f"Recorded {count} frame results in {args.output}")
    finally:
        player.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
