"""Mock sequence loader for smoke tests and CI — no dataset files required.

Generates random frames, timestamps, velocity, and acceleration so the
full training pipeline can be exercised without mounting any dataset.
"""

from typing import Dict, Optional
import numpy as np

from dataloader.base_loader import BaseSequenceLoader


class MockLoader(BaseSequenceLoader):
    """Generates synthetic frame data for a fixed number of steps.

    Args:
        n_frames: Number of frames per episode (default 200).
        img_h, img_w: Image dimensions (default 480×752, matching EuRoC cam0).
        seed: Optional random seed for reproducibility.
    """

    def __init__(self, n_frames: int = 200, img_h: int = 480,
                 img_w: int = 752, seed: Optional[int] = None):
        if n_frames < 1:
            raise ValueError("n_frames must be positive")
        self._n_frames = n_frames
        self._img_h = img_h
        self._img_w = img_w
        self._rng = np.random.default_rng(seed)
        self._frame_idx = 0
        self._done = False
        # Pre-generate all timestamps and kinematic data for the episode
        self._reset_buffers()

    def _reset_buffers(self) -> None:
        self._timestamps = list(np.linspace(0.0, self._n_frames / 20.0,
                                            self._n_frames))  # 20 Hz
        # Random smooth-ish velocity/acceleration (unit-scale)
        self._velocities     = self._rng.normal(0.0, 0.5, (self._n_frames, 3)).astype(np.float32)
        self._accelerations  = self._rng.normal(0.0, 0.1, (self._n_frames, 3)).astype(np.float32)

    def reset(self, sequence: Optional[str] = None) -> Dict:
        self._frame_idx = 0
        self._done = False
        self._reset_buffers()
        return self._get_obs()

    def step(self) -> Dict:
        if self._done:
            raise StopIteration("Episode exhausted — call reset().")
        self._frame_idx += 1
        if self._frame_idx >= self._n_frames:
            self._done = True
            self._frame_idx = self._n_frames - 1
        return self._get_obs()

    def __len__(self) -> int:
        return self._n_frames

    @property
    def done(self) -> bool:
        return self._done

    def _get_obs(self) -> Dict:
        i = self._frame_idx
        # Blank frame — avoids cv2 disk I/O while keeping correct dtype/shape
        frame = np.zeros((self._img_h, self._img_w, 3), dtype=np.uint8)
        return {
            "frame":        frame,
            "timestamp":    self._timestamps[i],
            "velocity":     self._velocities[i],
            "acceleration": self._accelerations[i],
            "gt_pose":      None,
        }
