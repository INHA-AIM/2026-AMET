# Compact, fixed-size road-corridor contract for real-time planning.
# Coordinates are metres in base_link: +x forward, +y left.

uint8 SOURCE_ROAD=1
uint8 SOURCE_YELLOW=2
uint8 SOURCE_CV_FALLBACK=4

std_msgs/Header header
uint64 frame_sequence
bool valid
uint8 point_count
uint8 source_flags
float32 confidence

bool surface_target_valid
amet_msgs/LanePoint surface_target

# Only entries [0, point_count) are valid; unused entries are zero-filled.
amet_msgs/LanePoint[6] center_points
float32[6] left_clearance_m
float32[6] right_clearance_m
