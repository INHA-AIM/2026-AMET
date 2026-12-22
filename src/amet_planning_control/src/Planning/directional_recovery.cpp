#include "Planning/directional_recovery.hpp"

#include <cmath>

#include "Planning/avoidance_latch.hpp"
#include "Planning/planning.hpp"

namespace
{
const PlanningLane * SparseLaneForRole(
  const PerceivedTrackGeometry & track, TrackPathRole role)
{
  switch (role) {
    case TrackPathRole::kTrackCenter: return &track.track_center;
    case TrackPathRole::kLeftLaneCenter: return &track.left_lane_center;
    case TrackPathRole::kRightLaneCenter: return &track.right_lane_center;
    default: return nullptr;
  }
}

const PathConditionReport * ConditionReportForRole(
  const TrackConditionReport & report, TrackPathRole role)
{
  switch (role) {
    case TrackPathRole::kTrackCenter: return &report.track_center;
    case TrackPathRole::kLeftLaneCenter: return &report.left_lane_center;
    case TrackPathRole::kRightLaneCenter: return &report.right_lane_center;
    default: return nullptr;
  }
}

bool AllowsSparseDirectionalRecovery(PathConditionStatus status) noexcept
{
  // 물리·안전 검사에서 거부한 경로를 원시 5선으로 우회하지 않는다. 점이
  // 부족하거나 지평이 짧아 21점 fit만 못 만든 경우에만 방향 힌트로 쓴다.
  return status == PathConditionStatus::kInvalidInput ||
         status == PathConditionStatus::kTooShort;
}
}  // namespace

ControlCommand MakeSparseDirectionalRecovery(
  const PerceivedTrackGeometry & sparse_track,
  const TrackConditionReport & condition_report, TrackPathRole role,
  const std::vector<Obstacle2D> & collision_obstacles,
  float64 previous_steering, float64 dt, float64 recovery_speed,
  const PlanningParameters & planning_parameters,
  const ControlParameters & control_parameters)
{
  const PlanningLane * sparse_lane = SparseLaneForRole(sparse_track, role);
  const PathConditionReport * report = ConditionReportForRole(condition_report, role);
  if (sparse_lane == nullptr || report == nullptr ||
    !AllowsSparseDirectionalRecovery(report->status))
  {
    return ControlCommand{};
  }
  ControlCommand command = FiveLineDirectionalRecoveryControl(
    *sparse_lane, previous_steering, dt, recovery_speed, control_parameters);
  if (!command.valid()) {return ControlCommand{};}

  // fallback 목표까지의 짧은 chord도 현재 약한 envelope와 직사각형 LiDAR
  // 충돌검사를 통과해야 한다. 21점에서 curvature/envelope/collision으로 거부한
  // 경로를 이 우회로로 다시 살리는 것은 허용하지 않는다.
  PlanningLane short_path = *sparse_lane;
  short_path.valid = true;
  short_path.path = {{0.0, 0.0}, command.target_point};
  short_path.heading_rad = std::atan2(command.target_point.y, command.target_point.x);
  if (!IsTrackPathInsideEnvelope(
      short_path, sparse_track.left_track_boundary,
      sparse_track.right_track_boundary, planning_parameters) ||
    !IsSweptVehiclePathClear(
      short_path.path, collision_obstacles, planning_parameters))
  {
    return ControlCommand{};
  }
  return command;
}
