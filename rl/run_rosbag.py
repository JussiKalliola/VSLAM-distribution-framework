#!/usr/bin/env python3
"""Run isolated DSLAM processes on a ROS 2 bag."""

import argparse
import math
import os
import secrets
import signal
import subprocess
import sys
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix
import rclpy

from play_rosbag import FramePlayer, play_bag


class SlamProcesses:
    """Own and stop the three processes started for one episode."""

    def __init__(self, executable, vocabulary, settings, result_dir, dataset):
        self._executable = str(executable)
        self._vocabulary = str(vocabulary)
        self._settings = str(settings)
        self._result_dir = Path(result_dir)
        self._dataset = dataset
        self._processes = {}

    def start(self):
        for role in ("TR", "LM", "LC"):
            env = os.environ.copy()
            env["SLAM_SYSTEM_ID"] = role
            env["DSLAM_RL_FRAME_ACK"] = "1"
            env["DSLAM_DATASET"] = self._dataset
            args = [
                self._executable, self._vocabulary, self._settings,
                str(self._result_dir) + "/", "false",
                f"KeyFrameTrajectory-{role}.txt", "true",
                "true" if role == "TR" else "false", "false", "/camera",
            ]
            log_path = self._result_dir / f"{role}.log"
            with log_path.open("x", encoding="utf-8") as log:
                self._processes[role] = subprocess.Popen(
                    args, env=env, stdout=log, stderr=subprocess.STDOUT,
                    start_new_session=True)

    def check_health(self):
        for role, process in self._processes.items():
            returncode = process.poll()
            if returncode is not None:
                raise RuntimeError(
                    f"{role} exited with status {returncode}; "
                    f"see {self._result_dir / (role + '.log')}")

    def stop(self, timeout):
        errors = []
        for process in self._processes.values():
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        deadline = time.monotonic() + timeout
        for role, process in self._processes.items():
            try:
                returncode = process.wait(timeout=max(0.0, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                errors.append(f"{role} did not stop in {timeout} seconds")
                continue
            if returncode != 0:
                errors.append(
                    f"{role} exited with status {returncode}; "
                    f"see {self._result_dir / (role + '.log')}")
        if errors:
            raise RuntimeError("; ".join(errors))


def _check_domain_is_empty(player):
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        rclpy.spin_once(player, timeout_sec=0.1)
    others = list(player.get_node_names_and_namespaces())
    others.remove((player.get_name(), player.get_namespace()))
    if others:
        raise RuntimeError(f"ROS domain already has nodes: {others}")


def run_episode(args, executable, episode_dir):
    episode_dir.mkdir(parents=True, exist_ok=False)
    for role in ("TR", "LM", "LC", "stats"):
        (episode_dir / "monocular" / role).mkdir(parents=True, exist_ok=True)
    processes = SlamProcesses(executable, args.vocabulary, args.settings,
                              episode_dir, args.dataset)
    player = FramePlayer(check_health=processes.check_health,
                         worker_timeout=args.worker_timeout)
    try:
        _check_domain_is_empty(player)
        processes.start()
        player.wait_ready(args.startup_timeout)
        partial = episode_dir / "frames.jsonl.partial"
        count = play_bag(player, args.bag, args.image_topic, partial,
                         args.frame_timeout, args.max_frames, args.playback_rate)
        processes.check_health()
        player.confirm_workers()
    except BaseException:
        try:
            processes.stop(args.shutdown_timeout)
        except RuntimeError as error:
            print(f"SLAM shutdown failed: {error}", file=sys.stderr)
        raise
    else:
        processes.stop(args.shutdown_timeout)
        os.link(partial, episode_dir / "frames.jsonl")
        partial.unlink()
        print(f"Episode {episode_dir.name}: recorded {count} frames")
    finally:
        player.destroy_node()


def main():
    parser = argparse.ArgumentParser(
        description="Run three DSLAM roles and record tracking results")
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--vocabulary", required=True, type=Path)
    parser.add_argument("--settings", required=True, type=Path)
    parser.add_argument("--dataset", required=True, choices=["EuRoC", "TUM"])
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--image-topic", default="/cam0/image_raw")
    parser.add_argument("--episodes", type=int, default=1)
    parser.add_argument("--max-frames", type=int)
    parser.add_argument("--domain-id", type=int)
    parser.add_argument("--startup-timeout", type=float, default=120.0)
    parser.add_argument("--frame-timeout", type=float, default=30.0)
    parser.add_argument("--worker-timeout", type=float, default=10.0)
    parser.add_argument("--playback-rate", type=float, default=1.0)
    parser.add_argument("--shutdown-timeout", type=float, default=60.0)
    args = parser.parse_args()
    if not args.bag.is_dir():
        parser.error("--bag must be a ROS 2 bag directory")
    if args.output_dir.resolve().is_relative_to(args.bag.resolve()):
        parser.error("--output-dir must not be inside the bag directory")
    if not args.vocabulary.is_file() or not args.settings.is_file():
        parser.error("--vocabulary and --settings must be files")
    if args.episodes <= 0 or (args.max_frames is not None and args.max_frames <= 0):
        parser.error("--episodes and --max-frames must be positive")
    if min(args.startup_timeout, args.frame_timeout, args.shutdown_timeout) <= 0:
        parser.error("timeouts must be positive")
    if not math.isfinite(args.worker_timeout) or args.worker_timeout <= 0:
        parser.error("--worker-timeout must be positive and finite")
    if not math.isfinite(args.playback_rate) or args.playback_rate <= 0:
        parser.error("--playback-rate must be positive and finite")
    if args.domain_id is None:
        args.domain_id = 10 + secrets.randbelow(190)
    if not 0 <= args.domain_id <= 232:
        parser.error("--domain-id must be between 0 and 232")

    os.environ["ROS_DOMAIN_ID"] = str(args.domain_id)
    executable = Path(get_package_prefix("orbslam3")) / "lib/orbslam3/mono"
    if not executable.is_file():
        raise FileNotFoundError(f"SLAM executable not found: {executable}")
    print(f"Using ROS domain {args.domain_id}", flush=True)
    rclpy.init()
    try:
        for episode in range(args.episodes):
            run_episode(args, executable, args.output_dir / f"episode-{episode:03d}")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
