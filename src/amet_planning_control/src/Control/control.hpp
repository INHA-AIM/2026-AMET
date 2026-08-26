#ifndef AMET_PLANNING_CONTROL__CONTROL__CONTROL_HPP_
#define AMET_PLANNING_CONTROL__CONTROL__CONTROL_HPP_
#include "Control/speed_governor.hpp"
#include "Global/global.hpp"
void ValidateControlParameters(const ControlParameters & parameters);
[[nodiscard]] ControlCommand AdvancedStanleyControl(
  const PlanningLane & lane, float64 actual_speed_mps,
  float64 previous_speed_command_mps, float64 previous_steering_angle_rad,
  float64 dt_sec, const ControlParameters & parameters,
  // 속도 조절기. 주지 않으면(nullptr) 예전 규칙 그대로 — 옵션으로 끄기 위한 것.
  const SpeedGovernorParameters * governor = nullptr,
  const SpeedGovernorInput * situation = nullptr,
  SpeedGovernorReport * governor_report = nullptr);
#endif
