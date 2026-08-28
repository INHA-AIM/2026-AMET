#ifndef AMET_PLANNING_CONTROL__PLANNING__PATH_CONDITIONER_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__PATH_CONDITIONER_HPP_

#include <cstddef>

#include "Global/global.hpp"

// 4~6개의 성긴 인지점을 차량이 실제로 따라갈 수 있는 짧은 연속 경로로 바꾼다.
// 사용자 조절값은 steering margin 하나로 유지하고, 실제 곡률 한계는 노드에서
// tan(maximum_steering_angle - margin) / wheelbase로 계산한다.
struct PathConditionerParameters
{
  bool enable{true};
  std::size_t output_point_count{21U};
  std::size_t minimum_input_point_count{4U};
  float64 anchor_distance_m{0.20};
  float64 minimum_horizon_m{0.25};
  float64 maximum_curvature_m_inv{1.80};
};

enum class PathConditionStatus
{
  kDisabled,
  kConditioned,
  kInvalidInput,
  kTooShort,
  kCurvatureExceeded,
  kSelfIntersection,
  kOutsideEnvelope
};

struct PathConditionReport
{
  PathConditionStatus status{PathConditionStatus::kInvalidInput};
  std::size_t input_point_count{0U};
  std::size_t used_input_point_count{0U};
  std::size_t output_point_count{0U};
  float64 maximum_curvature_m_inv{0.0};
  [[nodiscard]] bool valid() const noexcept
  {
    return status == PathConditionStatus::kDisabled ||
           status == PathConditionStatus::kConditioned;
  }
};

struct TrackConditionReport
{
  PathConditionReport track_center;
  PathConditionReport left_lane_center;
  PathConditionReport right_lane_center;
  std::size_t conditioned_count{0U};
  std::size_t rejected_count{0U};
};

void ValidatePathConditionerParameters(const PathConditionerParameters & parameters);

[[nodiscard]] float64 MaximumDiscreteCurvature(
  const std::vector<Point2D> & path) noexcept;

[[nodiscard]] bool PathSelfIntersects(const std::vector<Point2D> & path) noexcept;

[[nodiscard]] PlanningLane ConditionPath(
  const PlanningLane & input,
  const PlanningLane & left_boundary,
  const PlanningLane & right_boundary,
  const PlanningParameters & planning_parameters,
  const PathConditionerParameters & parameters,
  PathConditionReport & report);

// 경계는 원래 측정값으로 보존한다. 차량 원점에서 시작하도록 정제해야 하는 것은
// 실제 후보인 세 중심 경로뿐이며, 이후 PickTrackPath가 정제된 경로로 장애물과
// footprint를 다시 검사한다.
[[nodiscard]] PerceivedTrackGeometry ConditionTrackPaths(
  const PerceivedTrackGeometry & input,
  const PlanningParameters & planning_parameters,
  const PathConditionerParameters & parameters,
  TrackConditionReport & report);

[[nodiscard]] const char * PathConditionStatusName(PathConditionStatus status) noexcept;

#endif  // AMET_PLANNING_CONTROL__PLANNING__PATH_CONDITIONER_HPP_
