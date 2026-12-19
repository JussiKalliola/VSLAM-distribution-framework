import os
import csv
from typing import Dict, List, Optional
import numpy as np
import cv2

from dataloader.base_loader import BaseSequenceLoader
from utils.compute_state import compute_velocity_acceleration, extract_positions_from_gt


class EuRoCLoader(BaseSequenceLoader):
    """Loads EuRoC MAV dataset sequences frame by frame.

    Expected directory structure (standard EuRoC layout):
        <dataset_dir>/<sequence>/
            mav0/
                cam0/
                    data/           ← image files
                    data.csv        ← timestamp [ns], filename
                imu0/
                    data.csv        ← IMU measurements (optional)
                state_groundtruth_estimate0/
                    data.csv        ← ground-truth poses (optional)
    """

    def __init__(self, dataset_dir: str, sequences: List[str]):
        self._dataset_dir = dataset_dir
        self._sequences = sequences
        self._seq_idx = 0
        self._frame_idx = 0
        self._timestamps: List[float] = []
        self._image_paths: List[str] = []
        self._gt_poses: Optional[np.ndarray] = None  # (N, 4, 4)
        self._done = False

    # ------------------------------------------------------------------
    # BaseSequenceLoader interface
    # ------------------------------------------------------------------

    def reset(self, sequence: Optional[str] = None) -> Dict:
        if sequence is not None:
            if sequence in self._sequences:
                self._seq_idx = self._sequences.index(sequence)
            else:
                raise ValueError(f"Sequence '{sequence}' not in loader sequences.")
        self._frame_idx = 0
        self._done = False
        self._load_sequence(self._sequences[self._seq_idx])
        return self._get_obs()

    def step(self) -> Dict:
        if self._done:
            raise StopIteration("Sequence already exhausted — call reset().")
        self._frame_idx += 1
        if self._frame_idx >= len(self._image_paths):
            self._done = True
            self._frame_idx = len(self._image_paths) - 1
        return self._get_obs()

    def __len__(self) -> int:
        return len(self._image_paths)

    @property
    def done(self) -> bool:
        return self._done

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------

    def _load_sequence(self, sequence: str) -> None:
        seq_dir = os.path.join(self._dataset_dir, sequence, "mav0")
        cam_csv = os.path.join(seq_dir, "cam0", "data.csv")
        img_dir = os.path.join(seq_dir, "cam0", "data")

        self._timestamps = []
        self._image_paths = []

        with open(cam_csv, "r") as f:
            reader = csv.reader(f)
            next(reader)  # skip header
            for row in reader:
                ts_ns = int(row[0])
                fname = row[1].strip()
                self._timestamps.append(ts_ns * 1e-9)  # convert ns → s
                self._image_paths.append(os.path.join(img_dir, fname))

        # Load ground-truth poses if available (EuRoC GT is 200 Hz;
        # we keep only the N closest entries to camera timestamps).
        gt_csv = os.path.join(
            seq_dir, "state_groundtruth_estimate0", "data.csv"
        )
        if os.path.exists(gt_csv):
            self._gt_poses = self._load_gt_poses(gt_csv)
            # Align GT to camera timestamps (nearest-neighbour)
            self._gt_poses = self._align_gt_to_cam(
                self._gt_poses, self._gt_timestamps, self._timestamps
            )
        else:
            self._gt_poses = None
        self._positions = (
            extract_positions_from_gt(self._gt_poses)
            if self._gt_poses is not None else None
        )

    def _load_gt_poses(self, gt_csv: str) -> np.ndarray:
        poses = []
        self._gt_timestamps: List[float] = []
        with open(gt_csv, "r") as f:
            reader = csv.reader(f)
            next(reader)
            for row in reader:
                # columns: ts [ns], px, py, pz, qw, qx, qy, qz, ...
                self._gt_timestamps.append(int(row[0]) * 1e-9)
                p = np.array([float(v) for v in row[1:4]])
                q = np.array([float(v) for v in row[4:8]])  # qw, qx, qy, qz
                T = self._quat_to_se3(p, q)
                poses.append(T)
        return np.array(poses)  # (N_gt, 4, 4)

    @staticmethod
    def _align_gt_to_cam(
        gt_poses: np.ndarray,
        gt_ts: List[float],
        cam_ts: List[float],
    ) -> np.ndarray:
        """Return GT poses aligned to camera timestamps via nearest-neighbour."""
        gt_ts_arr = np.array(gt_ts)
        aligned = []
        for t in cam_ts:
            idx = int(np.argmin(np.abs(gt_ts_arr - t)))
            aligned.append(gt_poses[idx])
        return np.array(aligned)  # (N_cam, 4, 4)

    @staticmethod
    def _quat_to_se3(p: np.ndarray, q: np.ndarray) -> np.ndarray:
        """Convert position + quaternion (w, x, y, z) to 4×4 SE3 matrix."""
        w, x, y, z = q
        R = np.array([
            [1 - 2*(y*y + z*z),   2*(x*y - w*z),     2*(x*z + w*y)],
            [2*(x*y + w*z),       1 - 2*(x*x + z*z),  2*(y*z - w*x)],
            [2*(x*z - w*y),       2*(y*z + w*x),      1 - 2*(x*x + y*y)],
        ])
        T = np.eye(4)
        T[:3, :3] = R
        T[:3,  3] = p
        return T

    def _get_obs(self) -> Dict:
        idx = self._frame_idx
        frame = cv2.imread(self._image_paths[idx])
        if frame is None:
            raise FileNotFoundError(f"Cannot read image: {self._image_paths[idx]}")

        ts = self._timestamps[idx]
        velocity, acceleration = compute_velocity_acceleration(
            self._timestamps, idx,
            positions=self._positions,
        )
        gt_pose = self._gt_poses[idx] if self._gt_poses is not None else None

        return {
            "frame": frame,
            "timestamp": ts,
            "velocity": velocity,
            "acceleration": acceleration,
            "gt_pose": gt_pose,
        }
