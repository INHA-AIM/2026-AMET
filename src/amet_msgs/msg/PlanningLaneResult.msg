# Minimal yellow-centerline contract for planning/control.
# Fields with no valid value are set to zero and must be ignored when
# valid/has_corner is false.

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
