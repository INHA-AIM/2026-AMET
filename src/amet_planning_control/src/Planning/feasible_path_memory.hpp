#ifndef AMET_PLANNING_CONTROL__PLANNING__FEASIBLE_PATH_MEMORY_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__FEASIBLE_PATH_MEMORY_HPP_

#include <vector>

#include "Global/global.hpp"

struct PathConditionerParameters;

struct FeasiblePathMemoryParameters
{
  bool enable{true};
  float64 retention_sec{0.40};
  float64 maximum_pose_jump_m{0.50};
  float64 maximum_yaw_jump_rad{0.7853981634};
};

struct FeasiblePathRecoveryReport
{
  bool valid{false};
  bool expired{false};
  bool role_mismatch{false};
  bool pose_discontinuity{false};
  bool conditioning_failed{false};
  bool collision{false};
  float64 age_sec{0.0};
};

void ValidateFeasiblePathMemoryParameters(
  const FeasiblePathMemoryParameters & parameters);

// 인지 6점 메모리와 별개로, 실제로 경계·곡률·장애물 검사를 통과해 선택됐던
// 21점 경로 하나만 짧게 보관한다. 새 프레임이 실패하면 odom으로 옮기고 동일한
// 검사를 다시 통과한 경우에만 사용한다.
class FeasiblePathMemory
{
public:
  void Remember(
    const PlanningLane & lane, TrackPathRole role, const OdomPose2D & pose,
    float64 observation_time_sec);

  [[nodiscard]] PlanningLane Recover(
    const OdomPose2D & current_pose, float64 now_sec,
    const PlanningLane & left_boundary, const PlanningLane & right_boundary,
    const std::vector<Obstacle2D> & collision_obstacles,
    TrackPathRole required_role, const PlanningParameters & planning_parameters,
    const PathConditionerParameters & conditioner_parameters,
    const FeasiblePathMemoryParameters & parameters,
    FeasiblePathRecoveryReport & report);

  [[nodiscard]] TrackPathRole role() const noexcept {return role_;}
  void Reset() noexcept;

private:
  PlanningLane lane_;
  TrackPathRole role_{TrackPathRole::kNone};
  OdomPose2D pose_;
  float64 observation_time_sec_{0.0};
  uint64 frame_sequence_{0U};
  bool valid_{false};
};

#endif  // AMET_PLANNING_CONTROL__PLANNING__FEASIBLE_PATH_MEMORY_HPP_
