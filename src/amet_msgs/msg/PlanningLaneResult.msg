# Synchronized yellow-centerline and drivable-area contract.
# valid applies to path/heading; has_corner applies to distance_to_corner_m.
# The drivable grid is populated from the same frame even when path is invalid.

bool valid
uint64 frame_sequence
float32 confidence

# Ordered vehicle-frame path from near to far. Each point is in metres.
amet_msgs/LanePoint[] path

# Current/incoming path heading relative to vehicle-forward +x.
# Positive is left (counter-clockwise); negative is right.
float32 heading_rad

bool has_corner
float32 distance_to_corner_m

# Drivable-area grid generated from the same camera frame as path.
# Coordinate convention is fixed to the vehicle frame: +x forward, +y left.
# Cell centre:
#   x = drivable_x_min_m + (x_index + 0.5) * drivable_resolution_m
#   y = drivable_y_min_m + (y_index + 0.5) * drivable_resolution_m
# Flat-array index:
#   index = y_index * drivable_width + x_index
# Cell value follows OccupancyGrid convention:
#   0=drivable, 100=observed not drivable, -1=outside camera view/unknown.
float32 drivable_resolution_m
float32 drivable_x_min_m
float32 drivable_y_min_m
uint16 drivable_width
uint16 drivable_height
int8[] drivable_data

# White-boundary-derived paths generated from this same frame.
# Every path is ordered near-to-far in the vehicle frame (+x forward,
# +y left), in metres. A path/heading is usable only when its valid flag
# is true. The left/right paths are detected outer white boundaries;
# center, line1 and line2 are derived driving paths.
bool white_left_valid
float32 white_left_heading_rad
amet_msgs/LanePoint[] white_left_path

bool white_right_valid
float32 white_right_heading_rad
amet_msgs/LanePoint[] white_right_path

bool white_center_valid
float32 white_center_heading_rad
amet_msgs/LanePoint[] white_center_path

bool white_line1_valid
float32 white_line1_heading_rad
amet_msgs/LanePoint[] white_line1_path

bool white_line2_valid
float32 white_line2_heading_rad
amet_msgs/LanePoint[] white_line2_path
