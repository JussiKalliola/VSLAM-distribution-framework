from pathlib import Path
from typing import Optional, Tuple

import numpy as np

from dataloader.ros2_bag_loader import Ros2BagLoader
from utils.compute_state import extract_positions_from_gt


class EuRoCBagLoader(Ros2BagLoader):
    """EuRoC MAV dataset loader from ROS2 bags.

    Ground truth is read from gt.txt in the sequence directory.
    Format: # timestamp(s) tx ty tz qx qy qz qw
    """

    def _load_gt(
        self, seq_dir: Path, img_timestamps: np.ndarray
    ) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        gt_file = seq_dir / "gt.txt"
        if not gt_file.exists():
            return None, None

        gt_ts, gt_poses = [], []
        with open(gt_file) as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                parts = line.split()
                # ts tx ty tz qx qy qz qw
                p = np.array([float(parts[1]), float(parts[2]), float(parts[3])])
                qx, qy, qz, qw = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])
                gt_poses.append(self._quat_to_se3(p, np.array([qw, qx, qy, qz])))
                gt_ts.append(float(parts[0]))

        if not gt_poses:
            return None, None

        aligned = self._align_gt(np.array(gt_ts), np.array(gt_poses), img_timestamps)
        return aligned, extract_positions_from_gt(aligned)
