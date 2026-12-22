#include "Planning/feasible_path_memory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "Planning/avoidance_latch.hpp"
#include "Planning/path_conditioner.hpp"
#include "Planning/path_memory.hpp"
#include "Planning/planning.hpp"

void ValidateFeasiblePathMemoryParameters(
  const FeasiblePathMemoryParameters & parameters)
{
  if (!IsFinite(parameters.retention_sec) || parameters.retention_sec < 0.0 ||
    !IsFinite(parameters.maximum_pose_jump_m) || parameters.maximum_pose_jump_m <= 0.0 ||
    !IsFinite(parameters.maximum_yaw_jump_rad) || parameters.maximum_yaw_jump_rad <= 0.0)
  {
    throw std::invalid_argument("invalid feasible path memory parameters");
  }
}

void FeasiblePathMemory::Remember(
  const PlanningLane & lane, TrackPathRole role, const OdomPose2D & pose,
  float64 observation_time_sec)
{
  if (!IsUsableReferenceLane(lane) || !pose.valid || !IsFinite(observation_time_sec) ||
    role == TrackPathRole::kNone)
  {
    return;
  }
  // 20 Hz 제어 타이머가 같은 15 Hz 인지 프레임을 반복해도 TTL을 늘리지 않는다.
  if (valid_ && lane.frame_sequence == frame_sequence_) {return;}
  lane_ = lane;
  role_ = role;
  pose_ = pose;
  observation_time_sec_ = observation_time_sec;
  frame_sequence_ = lane.frame_sequence;
  valid_ = true;
}

PlanningLane FeasiblePathMemory::Recover(
  const OdomPose2D & current_pose, float64 now_sec,
  const PlanningLane & left_boundary, const PlanningLane & right_boundary,
  const std::vector<Obstacle2D> & collision_obstacles,
  TrackPathRole required_role, const PlanningParameters & planning_parameters,
  const PathConditionerParameters & conditioner_parameters,
  const FeasiblePathMemoryParameters & parameters,
  FeasiblePathRecoveryReport & report)
{
  report = FeasiblePathRecoveryReport{};
  if (!parameters.enable || !valid_ || !current_pose.valid || !IsFinite(now_sec)) {return {};}
  const float64 age = now_sec - observation_time_sec_;
  report.age_sec = age;
  if (!IsFinite(age) || age < 0.0 || age > parameters.retention_sec) {
    report.expired = true;
    Reset();
    return {};
  }
  if (required_role != TrackPathRole::kNone && role_ != required_role) {
    report.role_mismatch = true;
    return {};
  }
  const float64 translation = std::hypot(current_pose.x - pose_.x, current_pose.y - pose_.y);
  const float64 yaw_change = std::abs(NormalizeAngle(current_pose.yaw_rad - pose_.yaw_rad));
  if (translation > parameters.maximum_pose_jump_m ||
    yaw_change > parameters.maximum_yaw_jump_rad)
  {
    report.pose_discontinuity = true;
    Reset();
    return {};
  }

  PlanningLane carried = lane_;
  for (auto & point : carried.path) {
    point = TransformPointBetweenPoses(point, pose_, current_pose);
  }
  carried.path.erase(std::remove_if(carried.path.begin(), carried.path.end(),
    [](const Point2D & point) {
      return !IsFinite(point.x) || !IsFinite(point.y) || point.x < -0.05;
    }), carried.path.end());
  carried.valid = carried.path.size() >= conditioner_parameters.minimum_input_point_count;
  if (carried.valid) {
    carried.heading_rad = std::atan2(
      carried.path[1].y - carried.path[0].y,
      carried.path[1].x - carried.path[0].x);
  }

  PathConditionReport condition_report;
  PlanningLane recovered = ConditionPath(
    carried, left_boundary, right_boundary, planning_parameters,
    conditioner_parameters, condition_report);
  if (!condition_report.valid() || !IsUsableReferenceLane(recovered)) {
    report.conditioning_failed = true;
    return {};
  }
  if (!IsSweptVehiclePathClear(recovered.path, collision_obstacles, planning_parameters)) {
    report.collision = true;
    return {};
  }
  report.valid = true;
  return recovered;
}

void FeasiblePathMemory::Reset() noexcept
{
  lane_ = PlanningLane{};
  role_ = TrackPathRole::kNone;
  pose_ = OdomPose2D{};
  observation_time_sec_ = 0.0;
  frame_sequence_ = 0U;
  valid_ = false;
}
