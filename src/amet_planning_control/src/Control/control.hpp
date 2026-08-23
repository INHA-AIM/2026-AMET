#ifndef AMET_PLANNING_CONTROL__CONTROL__CONTROL_HPP_
#define AMET_PLANNING_CONTROL__CONTROL__CONTROL_HPP_
#include "Global/global.hpp"
void ValidateControlParameters(const ControlParameters & parameters);
[[nodiscard]] float64 CalculateCrossTrackError(
  const PathProjection & projection, float64 control_point_x);
[[nodiscard]] float64 CalculatePurePursuitSteering(
  const Point2D & target, float64 control_point_x, float64 wheelbase_m);
[[nodiscard]] float64 CalculatePdCorrection(
  float64 error_m, float64 previous_error_m, float64 dt_sec,
  const ControlParameters & parameters);
[[nodiscard]] float64 LimitSteeringCommand(
  float64 requested_rad, float64 previous_rad, float64 dt_sec,
  const ControlParameters & parameters);
[[nodiscard]] float64 CalculateSpeedCommand(
  const PlanningLane & lane, float64 steering_rad, float64 previous_speed_mps,
  float64 dt_sec, const ControlParameters & parameters);
[[nodiscard]] ControlCommand PurePursuitPdControl(
  const PlanningLane & lane, float64 actual_speed_mps,
  float64 previous_speed_command_mps, float64 previous_steering_angle_rad,
  float64 previous_cross_track_error_m, float64 dt_sec,
  const ControlParameters & parameters);
#endif
