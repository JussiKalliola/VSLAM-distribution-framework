"""Utility functions for computing per-frame kinematic features.

Velocity and acceleration are derived from ground-truth or estimated pose
timestamps using finite differences. When ground-truth poses are available
these give the exact camera linear velocity/acceleration; otherwise they
return zero vectors as placeholders until the SLAM backend provides them.
"""

from typing import List, Optional, Tuple
import numpy as np


def compute_velocity_acceleration(
    timestamps: List[float],
    current_idx: int,
    positions: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Compute velocity and acceleration at a given frame index.

    Args:
        timestamps: List of frame timestamps in seconds (length N).
        current_idx: Index of the current frame.
        positions: Optional (N, 3) array of camera positions (from GT poses).
                   If None, returns zero vectors.

    Returns:
        velocity    : np.ndarray (3,) m/s  — zero if positions unavailable
        acceleration: np.ndarray (3,) m/s² — zero if positions unavailable
    """
    zero_v = np.zeros(3, dtype=np.float32)
    zero_a = np.zeros(3, dtype=np.float32)

    if positions is None or len(positions) == 0:
        return zero_v, zero_a

    n = len(timestamps)
    i = current_idx

    # Velocity: central difference when neighbours available
    if i > 0 and i < n - 1:
        dt = timestamps[i + 1] - timestamps[i - 1]
        if abs(dt) < 1e-9:
            return zero_v, zero_a
        velocity = (positions[i + 1] - positions[i - 1]) / dt
    elif i > 0:
        dt = timestamps[i] - timestamps[i - 1]
        velocity = (positions[i] - positions[i - 1]) / max(dt, 1e-9)
    else:
        return zero_v, zero_a

    # Acceleration: second-order central difference
    if i > 0 and i < n - 1:
        dt_fwd = timestamps[i + 1] - timestamps[i]
        dt_bwd = timestamps[i] - timestamps[i - 1]
        dt_avg = (dt_fwd + dt_bwd) / 2.0
        if abs(dt_avg) < 1e-9:
            acceleration = zero_a
        else:
            v_fwd = (positions[i + 1] - positions[i]) / max(dt_fwd, 1e-9)
            v_bwd = (positions[i] - positions[i - 1]) / max(dt_bwd, 1e-9)
            acceleration = (v_fwd - v_bwd) / dt_avg
    else:
        acceleration = zero_a

    return velocity.astype(np.float32), acceleration.astype(np.float32)


def extract_positions_from_gt(gt_poses: np.ndarray) -> np.ndarray:
    """Extract (N, 3) position array from (N, 4, 4) SE3 pose matrices."""
    return gt_poses[:, :3, 3].astype(np.float32)
