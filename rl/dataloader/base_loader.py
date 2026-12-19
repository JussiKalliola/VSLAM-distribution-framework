from abc import ABC, abstractmethod
from typing import Dict, Iterator, Optional
import numpy as np


class BaseSequenceLoader(ABC):
    """Abstract base for frame-by-frame sequence loaders.

    Each iteration step returns a dict with:
        frame       : np.ndarray (H, W, 3) uint8 — camera image
        timestamp   : float — seconds since sequence start
        velocity    : np.ndarray (3,) — linear velocity estimate (m/s)
        acceleration: np.ndarray (3,) — linear acceleration (m/s²)
        gt_pose     : np.ndarray (4, 4) — ground-truth SE3 pose (or None)
    """

    @abstractmethod
    def reset(self, sequence: Optional[str] = None) -> Dict:
        """Reset to the beginning of (optionally a new) sequence.

        Returns the first observation dict.
        """

    @abstractmethod
    def step(self) -> Dict:
        """Advance by one frame and return the observation dict."""

    @abstractmethod
    def __len__(self) -> int:
        """Total number of frames in the current sequence."""

    @property
    @abstractmethod
    def done(self) -> bool:
        """True when the current sequence is exhausted."""

    def close(self) -> None:
        """Release resources held by the loader."""

    def __iter__(self) -> Iterator[Dict]:
        obs = self.reset()
        yield obs
        while not self.done:
            obs = self.step()
            if not self.done:
                yield obs
