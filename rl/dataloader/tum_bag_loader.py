from pathlib import Path
from typing import Optional, Tuple

import numpy as np

from dataloader.ros2_bag_loader import Ros2BagLoader
from utils.compute_state import extract_positions_from_gt


class TUMBagLoader(Ros2BagLoader):
    """TUM VI dataset loader from ROS2 bags.

    Ground truth is read from the /vrpn_client/raw_transform topic
    (geometry_msgs/TransformStamped) inside the same .db3 file.
    """

    GT_TOPIC = "/vrpn_client/raw_transform"

    def _load_gt(
        self, seq_dir: Path, img_timestamps: np.ndarray
    ) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        row = self._db.execute(
            "SELECT id, type FROM topics WHERE name=?", (self.GT_TOPIC,)
        ).fetchone()
        if row is None:
            return None, None
        gt_topic_id, gt_msgtype = row

        gt_ts, gt_poses = [], []
        for ts_ns, rawdata in self._db.execute(
            "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
            (gt_topic_id,),
        ):
            msg = self._typestore.deserialize_cdr(bytes(rawdata), gt_msgtype)
            t = msg.transform.translation
            r = msg.transform.rotation
            p = np.array([t.x, t.y, t.z])
            # geometry_msgs Quaternion uses (x, y, z, w) → convert to (w, x, y, z)
            gt_poses.append(self._quat_to_se3(p, np.array([r.w, r.x, r.y, r.z])))
            gt_ts.append(ts_ns * 1e-9)

        if not gt_poses:
            return None, None

        aligned = self._align_gt(np.array(gt_ts), np.array(gt_poses), img_timestamps)
        return aligned, extract_positions_from_gt(aligned)
