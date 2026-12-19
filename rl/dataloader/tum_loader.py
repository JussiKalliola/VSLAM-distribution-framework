import os
from typing import Dict, List, Optional
import numpy as np
import cv2

from dataloader.base_loader import BaseSequenceLoader
from utils.compute_state import compute_velocity_acceleration, extract_positions_from_gt


class TUMLoader(BaseSequenceLoader):
    """Loads TUM RGB-D dataset sequences frame by frame.

    Expected directory structure:
        <dataset_dir>/<sequence>/
            rgb.txt         ← timestamp filename pairs
            groundtruth.txt ← ground-truth trajectory (optional)
            rgb/            ← image files
    """

    def __init__(self, dataset_dir: str, sequences: List[str]):
        self._dataset_dir = dataset_dir
        self._sequences = sequences
        self._seq_idx = 0
        self._frame_idx = 0
        self._timestamps: List[float] = []
        self._image_paths: List[str] = []
        self._gt_poses: Optional[np.ndarray] = None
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
        seq_dir = os.path.join(self._dataset_dir, sequence)
        rgb_txt = os.path.join(seq_dir, "rgb.txt")

        self._timestamps = []
        self._image_paths = []

        with open(rgb_txt, "r") as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                parts = line.split()
                self._timestamps.append(float(parts[0]))
                self._image_paths.append(os.path.join(seq_dir, parts[1]))

        gt_txt = os.path.join(seq_dir, "groundtruth.txt")
        if os.path.exists(gt_txt):
            self._gt_poses, self._gt_timestamps = self._load_gt_poses(gt_txt)
            self._gt_poses = self._align_gt_to_cam(
                self._gt_poses, self._gt_timestamps, self._timestamps
            )
        else:
            self._gt_poses = None
        self._positions = (
            extract_positions_from_gt(self._gt_poses)
            if self._gt_poses is not None else None
        )

    def _load_gt_poses(self, gt_txt: str):
        poses, gt_ts = [], []
        with open(gt_txt, "r") as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                parts = line.split()
                # ts tx ty tz qx qy qz qw
                gt_ts.append(float(parts[0]))
                p = np.array([float(parts[1]), float(parts[2]), float(parts[3])])
                # TUM uses (qx, qy, qz, qw) — convert to (qw, qx, qy, qz)
                qx, qy, qz, qw = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])
                T = self._quat_to_se3(p, np.array([qw, qx, qy, qz]))
                poses.append(T)
        return np.array(poses), gt_ts

    @staticmethod
    def _align_gt_to_cam(
        gt_poses: np.ndarray,
        gt_ts: list,
        cam_ts: list,
    ) -> np.ndarray:
        gt_ts_arr = np.array(gt_ts)
        aligned = []
        for t in cam_ts:
            idx = int(np.argmin(np.abs(gt_ts_arr - t)))
            aligned.append(gt_poses[idx])
        return np.array(aligned)

    @staticmethod
    def _quat_to_se3(p: np.ndarray, q: np.ndarray) -> np.ndarray:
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
