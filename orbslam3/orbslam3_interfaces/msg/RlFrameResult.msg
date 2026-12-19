std_msgs/Header header
int32 tracking_state
bool pose_valid
# Camera pose in the SLAM world frame. Monocular scale is not fixed.
geometry_msgs/Pose camera_pose
# Time for TrackMonocular, in milliseconds.
float64 tracking_time_ms
