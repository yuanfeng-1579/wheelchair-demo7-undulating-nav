uint8 STONE=1
uint8 POTHOLE=2
uint8 SUSPECTED_NEGATIVE=3
uint8 UNKNOWN=4
uint8 classification
uint32 track_id
geometry_msgs/Pose bbox_pose
geometry_msgs/Vector3 bbox_size
geometry_msgs/Point32[] observed_boundary
uint32 effective_points
float32 confidence
float32 observed_height
bool height_valid
# depth is a positive magnitude below the reference surface.
# Set depth_valid=false when bottom evidence cannot support a measurement.
float32 observed_depth
bool depth_valid
float32 observed_area
# No offline A/B/C truth category is exposed to the perception algorithm.
