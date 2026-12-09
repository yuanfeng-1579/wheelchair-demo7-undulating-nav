# header stamp is the newest contributing input scan stamp; output_stamp records output.
std_msgs/Header header
builtin_interfaces/Time output_stamp
uint8 SINGLE_FRAME=1
uint8 THREE_FRAME=3
uint8 mode
uint8 frames_used
# <= 0.300 s, at most 3 consecutive frames. Pose compensation required when moving.
float32 observation_window_sec
bool pose_compensated
bool reference_reliable
lidar3d_interfaces/GroundPlane[] reference_planes
lidar3d_interfaces/Detection[] detections
