#ifndef AMET_PLANNING_CONTROL__PLANNING__DIRECTIONAL_RECOVERY_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__DIRECTIONAL_RECOVERY_HPP_

#include <vector>

#include "Control/control.hpp"
#include "Planning/path_conditioner.hpp"

// 21점 fit 실패 원인과 원시 5선의 현재 안전성을 함께 확인한 뒤, 허용되는
// 경우에만 저속 방향 보정 명령을 만든다. invalid command는 이전 조향 유지
// creep으로 내려가야 한다.
[[nodiscard]] ControlCommand MakeSparseDirectionalRecovery(
  const PerceivedTrackGeometry & sparse_track,
  const TrackConditionReport & condition_report, TrackPathRole role,
  const std::vector<Obstacle2D> & collision_obstacles,
  float64 previous_steering_angle_rad, float64 dt_sec,
  float64 recovery_speed_mps,
  const PlanningParameters & planning_parameters,
  const ControlParameters & control_parameters);

#endif  // AMET_PLANNING_CONTROL__PLANNING__DIRECTIONAL_RECOVERY_HPP_
