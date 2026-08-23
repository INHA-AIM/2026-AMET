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
# Cell value: 0=drivable, 100=not drivable.
float32 drivable_resolution_m
float32 drivable_x_min_m
float32 drivable_y_min_m
uint16 drivable_width
uint16 drivable_height
int8[] drivable_data
