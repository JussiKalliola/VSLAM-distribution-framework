import sqlite3
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from dataloader.base_loader import BaseSequenceLoader
from utils.compute_state import compute_velocity_acceleration

try:
    from rosbags.typesys import Stores, get_typestore as _get_typestore
    _TYPESTORE = _get_typestore(Stores.ROS2_HUMBLE)
except ImportError:
    _TYPESTORE = None


class Ros2BagLoader(BaseSequenceLoader):
    """Lazy ROS2 SQLite3 bag loader — reads one frame per step().

    Image bytes are fetched on demand via a forward sqlite3 cursor;
    only timestamps and GT poses are loaded eagerly at init (< 1 MB).

    Subclasses override _load_gt() for dataset-specific ground truth.
    """

    IMAGE_TOPIC = "/cam0/image_raw"

    def __init__(self, dataset_dir: str, sequences: List[str]):
        self._db: Optional[sqlite3.Connection] = None
        if _TYPESTORE is None:
            raise ImportError("rosbags is required: pip install 'rosbags>=0.9'")

        self._dataset_dir = Path(dataset_dir)
        self._sequences = list(sequences)
        self._seq_idx = 0
        self._typestore = _TYPESTORE

        self._timestamps: List[float] = []
        self._n_frames: int = 0
        self._gt_poses: Optional[np.ndarray] = None
        self._positions: Optional[np.ndarray] = None

        self._topic_id: int = 0
        self._topic_msgtype: str = ""

        self._cursor: Optional[sqlite3.Cursor] = None
        self._cached_frame: Optional[np.ndarray] = None
        self._frame_idx: int = 0
        self._done: bool = False

        self._load_sequence(self._sequences[0])

    # ------------------------------------------------------------------
    # BaseSequenceLoader interface
    # ------------------------------------------------------------------

    def reset(self, sequence: Optional[str] = None) -> Dict:
        if sequence is not None:
            if sequence not in self._sequences:
                raise ValueError(f"Sequence '{sequence}' not in loader sequences.")
            new_idx = self._sequences.index(sequence)
            if new_idx != self._seq_idx:
                self._seq_idx = new_idx
                self._load_sequence(self._sequences[self._seq_idx])
                return self._get_obs()
        self._reopen_cursor()
        self._cached_frame = None
        self._frame_idx = 0
        self._done = False
        return self._get_obs()

    def step(self) -> Dict:
        if self._done:
            raise StopIteration("Sequence exhausted — call reset().")
        self._frame_idx += 1
        if self._frame_idx >= self._n_frames:
            self._done = True
            self._frame_idx = self._n_frames - 1
            # Cursor is exhausted at this point; return the cached last frame.
            return self._make_obs_from_cache()
        return self._get_obs()

    def __len__(self) -> int:
        return self._n_frames

    @property
    def done(self) -> bool:
        return self._done

    def close(self) -> None:
        if self._db is not None:
            self._db.close()
            self._db = None

    def __del__(self):
        self.close()

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _load_sequence(self, sequence: str) -> None:
        if self._db is not None:
            self._db.close()
            self._db = None

        seq_dir = self._dataset_dir / sequence
        db_path = seq_dir / f"{sequence}.db3"

        if not db_path.is_file():
            raise FileNotFoundError(f"ROS2 bag not found: {db_path}")
        self._db = sqlite3.connect(f"{db_path.as_uri()}?mode=ro", uri=True)
        row = self._db.execute(
            "SELECT id, type FROM topics WHERE name=?", (self.IMAGE_TOPIC,)
        ).fetchone()
        if row is None:
            raise RuntimeError(f"Topic {self.IMAGE_TOPIC!r} not found in {db_path}")
        self._topic_id, self._topic_msgtype = row

        ts_rows = self._db.execute(
            "SELECT timestamp FROM messages WHERE topic_id=? ORDER BY timestamp",
            (self._topic_id,),
        ).fetchall()
        self._timestamps = [r[0] * 1e-9 for r in ts_rows]
        self._n_frames = len(self._timestamps)
        if not self._n_frames:
            raise ValueError(f"No images in {db_path} on {self.IMAGE_TOPIC}")

        # _load_gt may use self._db, so it is called after the connection is open.
        self._gt_poses, self._positions = self._load_gt(
            seq_dir, np.array(self._timestamps)
        )

        self._cached_frame = None
        self._frame_idx = 0
        self._done = False
        self._reopen_cursor()

    def _reopen_cursor(self) -> None:
        """Reset the forward-only image data cursor to the beginning."""
        self._cursor = self._db.execute(
            "SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp",
            (self._topic_id,),
        )

    def _get_obs(self) -> Dict:
        row = self._cursor.fetchone()
        if row is not None:
            gray = self._decode_gray(bytes(row[0]))
            self._cached_frame = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        return self._make_obs_from_cache()

    def _make_obs_from_cache(self) -> Dict:
        if self._cached_frame is None:
            frame = np.zeros((480, 752, 3), dtype=np.uint8)
        else:
            frame = self._cached_frame
        idx = self._frame_idx
        ts = self._timestamps[idx]
        velocity, acceleration = compute_velocity_acceleration(
            self._timestamps, idx, self._positions
        )
        gt_pose = self._gt_poses[idx] if self._gt_poses is not None else None
        return {
            "frame": frame,
            "timestamp": ts,
            "velocity": velocity,
            "acceleration": acceleration,
            "gt_pose": gt_pose,
        }

    def _decode_gray(self, rawdata: bytes) -> np.ndarray:
        """Decode CDR image blob → (H, W) uint8 grayscale."""
        msg = self._typestore.deserialize_cdr(rawdata, self._topic_msgtype)
        if msg.encoding == "mono8":
            return np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
        if msg.encoding == "mono16":
            raw16 = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            return (raw16 >> 8).astype(np.uint8)
        raise ValueError(f"Unsupported image encoding: {msg.encoding!r}")

    # ------------------------------------------------------------------
    # GT loading — override in subclasses
    # ------------------------------------------------------------------

    def _load_gt(
        self, seq_dir: Path, img_timestamps: np.ndarray
    ) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """Return (gt_poses (N,4,4), positions (N,3)) aligned to img_timestamps.

        Default: no GT available.
        """
        return None, None

    # ------------------------------------------------------------------
    # Shared static helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _align_gt(
        gt_ts: np.ndarray, gt_poses: np.ndarray, img_ts: np.ndarray
    ) -> np.ndarray:
        """Nearest-neighbour align gt_poses to img_timestamps."""
        aligned = []
        for t in img_ts:
            idx = int(np.argmin(np.abs(gt_ts - t)))
            aligned.append(gt_poses[idx])
        return np.array(aligned, dtype=np.float64)

    @staticmethod
    def _quat_to_se3(p: np.ndarray, q_wxyz: np.ndarray) -> np.ndarray:
        """Build 4×4 SE3 from position p and quaternion q_wxyz = (w, x, y, z)."""
        w, x, y, z = q_wxyz
        R = np.array([
            [1 - 2*(y*y + z*z),  2*(x*y - w*z),     2*(x*z + w*y)],
            [2*(x*y + w*z),      1 - 2*(x*x + z*z),  2*(y*z - w*x)],
            [2*(x*z - w*y),      2*(y*z + w*x),      1 - 2*(x*x + y*y)],
        ])
        T = np.eye(4)
        T[:3, :3] = R
        T[:3,  3] = p
        return T
