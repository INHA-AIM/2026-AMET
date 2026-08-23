#ifndef AMET_CONTROL__GLOBAL__GLOBAL_HPP_
#define AMET_CONTROL__GLOBAL__GLOBAL_HPP_

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

namespace amet_control
{

using uint64 = std::uint64_t;
using float64 = double;

inline constexpr float64 c_PI = 3.14159265358979323846;
inline constexpr float64 c_MIN_SEGMENT_LENGTH_SQUARED = 1.0e-10;
inline constexpr float64 c_MIN_CURVATURE = 1.0e-9;

struct Point2D
{
  float64 x{0.0};
  float64 y{0.0};
};

struct PlanningLane
{
  bool valid{false};
  uint64 frame_sequence{0};
  float64 confidence{0.0};
  std::vector<Point2D> path;
  float64 heading_rad{0.0};
  bool has_corner{false};
  float64 distance_to_corner_m{0.0};
};

struct ControlParameters
{
  float64 wheelbase_m{0.18};
  float64 control_point_offset_m{0.0};
  float64 cruise_speed_mps{0.10};
  float64 corner_speed_mps{0.06};
  float64 corner_slow_distance_m{0.65};
  float64 lookahead_min_m{0.12};
  float64 lookahead_max_m{0.40};
  float64 lookahead_speed_gain_sec{1.0};
  float64 corner_lookahead_m{0.06};
  bool enable_corner_shortcut{true};
  float64 corner_shortcut_lookahead_m{0.25};
  float64 corner_shortcut_stanley_gain_scale{0.40};
  float64 minimum_confidence{0.50};
  float64 stanley_gain_low_speed{1.4};
  float64 stanley_gain_high_speed{0.1};
  float64 gain_speed_min_mps{0.0};
  float64 gain_speed_max_mps{1.0};
  float64 stanley_softening_mps{0.3};
  float64 maximum_speed_mps{0.30};
  float64 maximum_steering_angle_rad{0.60};
  float64 maximum_steering_rate_rps{1.5};
  float64 maximum_yaw_rate_rps{0.80};
  float64 maximum_lateral_acceleration_mps2{0.40};
  float64 maximum_acceleration_mps2{0.25};
  float64 maximum_deceleration_mps2{0.50};
};

enum class ControlStatus
{
  kTracking,
  kInvalidLane,
  kLowConfidence,
  kInvalidPath,
  kInvalidCorner,
  kInvalidInput,
};

struct ControlCommand
{
  ControlStatus status{ControlStatus::kInvalidInput};
  float64 linear_velocity_mps{0.0};
  float64 angular_velocity_rps{0.0};
  float64 steering_angle_rad{0.0};
  float64 cross_track_error_m{0.0};
  float64 heading_error_rad{0.0};
  float64 stanley_gain{0.0};
  float64 lookahead_distance_m{0.0};
  Point2D target_point;

  [[nodiscard]] bool valid() const noexcept
  {
    return status == ControlStatus::kTracking;
  }
};

struct PathProjection
{
  bool valid{false};
  float64 x{0.0};
  float64 y{0.0};
  float64 tangent_x{1.0};
  float64 tangent_y{0.0};
  std::size_t segment_index{0};
};

struct PathTarget
{
  bool valid{false};
  Point2D point;
  float64 tangent_x{1.0};
  float64 tangent_y{0.0};
};

[[nodiscard]] bool IsFinite(float64 value) noexcept;
[[nodiscard]] float64 ClampValue(float64 value, float64 minimum, float64 maximum);
[[nodiscard]] float64 NormalizeAngle(float64 angle) noexcept;
[[nodiscard]] float64 Normalize2D(float64 x, float64 y) noexcept;
[[nodiscard]] PathProjection FindClosestPathProjection(
  const std::vector<Point2D> & path, float64 control_point_x);
[[nodiscard]] PathTarget FindLookaheadPathTarget(
  const std::vector<Point2D> & path,
  const PathProjection & projection,
  float64 lookahead_distance_m);
[[nodiscard]] float64 DynamicLookaheadDistance(
  float64 speed_mps,
  float64 minimum_lookahead_m,
  float64 maximum_lookahead_m,
  float64 speed_gain_sec);
[[nodiscard]] float64 InterpolateStanleyGain(
  float64 speed_mps,
  float64 minimum_speed_mps,
  float64 maximum_speed_mps,
  float64 low_speed_gain,
  float64 high_speed_gain);
[[nodiscard]] float64 BicycleYawRate(
  float64 linear_velocity_mps,
  float64 steering_angle_rad,
  float64 wheelbase_m);
[[nodiscard]] std::string_view ControlStatusMessage(ControlStatus status) noexcept;

}  // namespace amet_control

#endif  // AMET_CONTROL__GLOBAL__GLOBAL_HPP_
