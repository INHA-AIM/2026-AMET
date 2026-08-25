#ifndef AMET_PLANNING_CONTROL__CORRIDOR__CORRIDOR_HPP_
#define AMET_PLANNING_CONTROL__CORRIDOR__CORRIDOR_HPP_

#include <cstddef>
#include <string_view>
#include <vector>

#include "Global/global.hpp"

struct CorridorSample
{
  Point2D center;
  float64 left_clearance_m{0.0};
  float64 right_clearance_m{0.0};
};

struct CorridorParameters
{
  float64 wheelbase_m{0.18};
  float64 cruise_speed_mps{0.30};
  float64 maximum_steering_angle_rad{0.3490658504};
  float64 maximum_steering_rate_rps{10.471975512};
  float64 maximum_yaw_rate_rps{0.80};
  float64 maximum_lateral_acceleration_mps2{0.40};
  float64 maximum_acceleration_mps2{0.25};
  float64 maximum_deceleration_mps2{0.50};
  float64 maximum_curvature_m_inv{1.80};
  float64 vehicle_radius_m{0.17};
  float64 boundary_margin_m{0.02};
  float64 maximum_terminal_offset_m{0.18};
  float64 obstacle_reaction_time_sec{0.80};
  float64 obstacle_detection_min_m{0.45};
  float64 obstacle_detection_max_m{1.30};
  float64 obstacle_braking_deceleration_mps2{0.50};
  float64 previous_offset_weight{2.0};
  float64 potential_field_weight{0.002};
  float64 degraded_maximum_speed_mps{0.15};
};

enum class CorridorPlanStatus
{
  kPlanned, kInvalidCorridor, kBoundaryViolation, kCurvatureViolation,
  kOrderViolation, kObstacleCollision, kNoSafePath
};

struct CorridorCandidate
{
  bool valid{false};
  CorridorPlanStatus status{CorridorPlanStatus::kInvalidCorridor};
  std::vector<Point2D> path;
  float64 terminal_offset_m{0.0};
  float64 maximum_curvature_m_inv{0.0};
  float64 cost{0.0};
};

struct CorridorPlan
{
  CorridorPlanStatus status{CorridorPlanStatus::kInvalidCorridor};
  CorridorCandidate selected;
  std::vector<CorridorCandidate> candidates;
  float64 obstacle_detection_range_m{0.0};
  [[nodiscard]] bool valid() const noexcept
  {
    return status == CorridorPlanStatus::kPlanned && selected.valid;
  }
};

void ValidateCorridorParameters(const CorridorParameters & parameters);
[[nodiscard]] float64 SpeedDependentObstacleRange(
  float64 speed_mps, const CorridorParameters & parameters);
[[nodiscard]] CorridorCandidate FitCorridorBezier(
  const std::vector<CorridorSample> & corridor, std::size_t point_count,
  float64 terminal_offset_m, const std::vector<Obstacle2D> & obstacles,
  float64 obstacle_detection_range_m, const CorridorParameters & parameters);
[[nodiscard]] CorridorPlan PlanRoadCorridor(
  const std::vector<CorridorSample> & corridor,
  const std::vector<Obstacle2D> & obstacles, float64 speed_mps,
  float64 previous_offset_m, int latched_direction,
  const CorridorParameters & parameters);
[[nodiscard]] ControlCommand SurfaceTargetControl(
  const Point2D & target, float64 previous_speed_mps,
  float64 previous_steering_rad, float64 dt_sec,
  const CorridorParameters & parameters);
[[nodiscard]] ControlCommand AdaptivePurePursuit(
  const CorridorCandidate & path, float64 measured_speed_mps,
  float64 previous_speed_mps, float64 previous_steering_rad,
  float64 dt_sec, bool degraded,
  const CorridorParameters & parameters);
[[nodiscard]] std::string_view CorridorPlanStatusMessage(
  CorridorPlanStatus status) noexcept;

#endif  // AMET_PLANNING_CONTROL__CORRIDOR__CORRIDOR_HPP_
