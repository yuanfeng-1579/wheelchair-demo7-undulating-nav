# Complete ray lattice. All per-ray arrays have horizontal_count * vertical_count
# entries. Row-major index = vertical_index * horizontal_count + horizontal_index.
# Never drop invalid returns or reconstruct invalid rays from a filtered cloud.
# Frame axes: X forward, Y left, Z up. Angles in radians, ranges in metres.
std_msgs/Header header
# Native Gazebo message callback sequence; gaps reveal bridge/transport loss.
uint64 sequence
builtin_interfaces/Time scan_end
uint32 horizontal_count
uint32 vertical_count
float32 range_min
float32 range_max
uint32[] horizontal_index
uint32[] vertical_index
float32[] azimuth
float32[] elevation
float32[] time_offset_sec
# Preserve raw values including NaN/Inf. Do not substitute ground truth.
float32[] ranges
uint8 VALID=0
uint8 NO_RETURN=1
uint8 BELOW_MIN=2
uint8 ABOVE_MAX=3
uint8 INVALID_UNCLASSIFIED=255
# Only assign a specific cause when the source supplies evidence of that cause.
uint8[] return_state
