#ifndef AMET_PLANNING_CONTROL__CONTROL__CONTROL_HPP_
#define AMET_PLANNING_CONTROL__CONTROL__CONTROL_HPP_
#include <string_view>

#include "Global/global.hpp"

enum class ControllerMode {kStanley, kPurePursuit};

[[nodiscard]] ControllerMode ParseControllerMode(std::string_view value);
[[nodiscard]] const char * ControllerModeName(ControllerMode mode) noexcept;

void ValidateControlParameters(const ControlParameters & parameters);
[[nodiscard]] ControlCommand AdvancedStanleyControl(
  const PlanningLane & lane, float64 actual_speed_mps,
  float64 previous_speed_command_mps, float64 previous_steering_angle_rad,
  float64 dt_sec, const ControlParameters & parameters,
  float64 planned_speed_limit_mps = -1.0);
// 차량 rear-axle 원점에서 경로의 속도 적응 lookahead 점을 겨냥한다. 출력 제한과
// 속도 제한은 활성 Stanley와 동일해서 두 제어기의 조향 방식만 공정하게 비교된다.
[[nodiscard]] ControlCommand AdaptivePurePursuitControl(
  const PlanningLane & lane, float64 actual_speed_mps,
  float64 previous_speed_command_mps, float64 previous_steering_angle_rad,
  float64 dt_sec, const ControlParameters & parameters,
  float64 planned_speed_limit_mps = -1.0);

[[nodiscard]] ControlCommand TrackingControl(
  ControllerMode mode, const PlanningLane & lane, float64 actual_speed_mps,
  float64 previous_speed_command_mps, float64 previous_steering_angle_rad,
  float64 dt_sec, const ControlParameters & parameters,
  float64 planned_speed_limit_mps = -1.0);

// 21점 생성 실패 시 성긴 인지선의 근거리 방향만 제한적으로 사용한다.
// 원시선을 정상 경로처럼 추종하지 않고, PP 조향을 이전 조향에 blend한 뒤
// 정상 제어기와 같은 조향각·조향 변화율·yaw-rate 제한을 적용한다.
[[nodiscard]] ControlCommand FiveLineDirectionalRecoveryControl(
  const PlanningLane & sparse_lane, float64 previous_steering_angle_rad,
  float64 dt_sec, float64 recovery_speed_mps,
  const ControlParameters & parameters);
#endif
