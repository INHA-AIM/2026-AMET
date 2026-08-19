# Technique-agnostic perception output contract, version 0.

builtin_interfaces/Time stamp
bool valid

float32 road_lateral_error_m
float32 road_heading_error_rad

bool cone_detected
float32 cone_bearing_rad
float32 cone_range_m
float32 cone_confidence

uint8 TRAFFIC_UNKNOWN=0
uint8 TRAFFIC_RED=1
uint8 TRAFFIC_YELLOW=2
uint8 TRAFFIC_GREEN=3
uint8 traffic_state
float32 traffic_confidence
bool traffic_confirmed
