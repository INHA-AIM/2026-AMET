#ifndef AMET_PLANNING_CONTROL__CONTROL__CONTROL_HPP_
#define AMET_PLANNING_CONTROL__CONTROL__CONTROL_HPP_
#include "Global/global.hpp"
void ValidateControlParameters(const ControlParameters & parameters);
[[nodiscard]] ControlCommand AdvancedStanleyControl(
  const PlanningLane & lane, float64 actual_speed_mps,
  float64 previous_speed_command_mps, float64 previous_steering_angle_rad,
  float64 dt_sec, const ControlParameters & parameters);
#endif
