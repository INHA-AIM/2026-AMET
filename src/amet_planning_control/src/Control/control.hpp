#ifndef AMET_PLANNING_CONTROL__CONTROL__CONTROL_HPP_
#define AMET_PLANNING_CONTROL__CONTROL__CONTROL_HPP_
#include "Global/global.hpp"
void ValidateControlParameters(const ControlParameters & parameters);
[[nodiscard]] ControlCommand AdvancedStanleyControl(
  const PlanningLane & lane, float64 actual_speed_mps,
  float64 previous_speed_command_mps, float64 previous_steering_angle_rad,
  float64 dt_sec, const ControlParameters & parameters);
// 차량 rear-axle 원점에서 경로의 속도 적응 lookahead 점을 겨냥한다. 출력 제한과
// 속도 제한은 활성 Stanley와 동일해서 두 제어기의 조향 방식만 공정하게 비교된다.
[[nodiscard]] ControlCommand AdaptivePurePursuitControl(
  const PlanningLane & lane, float64 actual_speed_mps,
  float64 previous_speed_command_mps, float64 previous_steering_angle_rad,
  float64 dt_sec, const ControlParameters & parameters);
#endif
