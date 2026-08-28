#include "Global/global.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

using namespace std;

bool IsFinite(float64 value) noexcept
{
  return std::isfinite(value);
}

float64 ClampValue(float64 value, float64 minimum, float64 maximum)
{
  if (!IsFinite(value) || !IsFinite(minimum) || !IsFinite(maximum) || minimum > maximum) {
    throw std::invalid_argument("ClampValue received an invalid range or value");
  }
  return std::clamp(value, minimum, maximum);
}

float64 NormalizeAngle(float64 angle) noexcept
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

float64 Normalize2D(float64 x, float64 y) noexcept
{
  return std::hypot(x, y);
}

PathProjection FindClosestPathProjection(
  const std::vector<Point2D> & path, float64 control_point_x)
{
  PathProjection closest;
  float64 closest_distance_squared = std::numeric_limits<float64>::infinity();

  for (std::size_t index = 0; index + 1 < path.size(); ++index) {
    const auto & first = path[index];
    const auto & second = path[index + 1];
    const float64 dx = second.x - first.x;
    const float64 dy = second.y - first.y;
    const float64 length_squared = dx * dx + dy * dy;
    if (length_squared <= c_MIN_SEGMENT_LENGTH_SQUARED ||
      std::max(first.x, second.x) <= control_point_x)
    {
      continue;
    }

    const float64 projection_ratio = ClampValue(
      ((control_point_x - first.x) * dx - first.y * dy) / length_squared,
      0.0, 1.0);
    const float64 projection_x = first.x + projection_ratio * dx;
    const float64 projection_y = first.y + projection_ratio * dy;
    const float64 error_x = projection_x - control_point_x;
    const float64 distance_squared = error_x * error_x + projection_y * projection_y;

    if (distance_squared < closest_distance_squared) {
      const float64 length = std::sqrt(length_squared);
      closest_distance_squared = distance_squared;
      closest.valid = true;
      closest.x = projection_x;
      closest.y = projection_y;
      closest.tangent_x = dx / length;
      closest.tangent_y = dy / length;
      closest.segment_index = index;
    }
  }
  return closest;
}

PathTarget FindLookaheadPathTarget(
  const std::vector<Point2D> & path,
  const PathProjection & projection,
  float64 lookahead_distance_m)
{
  PathTarget target;
  if (!projection.valid || !IsFinite(lookahead_distance_m) || lookahead_distance_m < 0.0 ||
    path.size() < 2 || projection.segment_index + 1 >= path.size())
  {
    return target;
  }

  float64 remaining_distance = lookahead_distance_m;
  Point2D segment_start{projection.x, projection.y};
  float64 last_tangent_x = projection.tangent_x;
  float64 last_tangent_y = projection.tangent_y;

  for (std::size_t index = projection.segment_index; index + 1 < path.size(); ++index) {
    const Point2D segment_end = path[index + 1];
    const float64 dx = segment_end.x - segment_start.x;
    const float64 dy = segment_end.y - segment_start.y;
    const float64 segment_length = Normalize2D(dx, dy);

    if (segment_length <= std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED)) {
      segment_start = segment_end;
      continue;
    }

    last_tangent_x = dx / segment_length;
    last_tangent_y = dy / segment_length;
    if (remaining_distance < segment_length) {
      const float64 ratio = remaining_distance / segment_length;
      target.valid = true;
      target.point.x = segment_start.x + ratio * dx;
      target.point.y = segment_start.y + ratio * dy;
      target.tangent_x = last_tangent_x;
      target.tangent_y = last_tangent_y;
      return target;
    }

    remaining_distance -= segment_length;
    segment_start = segment_end;
  }

  target.valid = true;
  target.point = path.back();
  target.tangent_x = last_tangent_x;
  target.tangent_y = last_tangent_y;
  return target;
}

float64 DynamicLookaheadDistance(
  float64 speed_mps,
  float64 minimum_lookahead_m,
  float64 maximum_lookahead_m,
  float64 speed_gain_sec)
{
  if (!IsFinite(speed_mps) || !IsFinite(minimum_lookahead_m) ||
    !IsFinite(maximum_lookahead_m) || !IsFinite(speed_gain_sec) ||
    minimum_lookahead_m <= 0.0 || maximum_lookahead_m < minimum_lookahead_m ||
    speed_gain_sec < 0.0)
  {
    throw std::invalid_argument("invalid dynamic lookahead input");
  }

  return ClampValue(
    minimum_lookahead_m + std::abs(speed_mps) * speed_gain_sec,
    minimum_lookahead_m,
    maximum_lookahead_m);
}

float64 InterpolateStanleyGain(
  float64 speed_mps, float64 minimum_speed_mps, float64 maximum_speed_mps,
  float64 low_speed_gain, float64 high_speed_gain)
{
  if (!IsFinite(speed_mps) || !IsFinite(minimum_speed_mps) ||
    !IsFinite(maximum_speed_mps) || !IsFinite(low_speed_gain) ||
    !IsFinite(high_speed_gain) || maximum_speed_mps <= minimum_speed_mps)
  {
    throw std::invalid_argument("invalid Stanley gain interpolation input");
  }
  const float64 ratio = ClampValue(
    (std::abs(speed_mps) - minimum_speed_mps) /
    (maximum_speed_mps - minimum_speed_mps), 0.0, 1.0);
  return low_speed_gain + ratio * (high_speed_gain - low_speed_gain);
}

float64 BicycleYawRate(
  float64 linear_velocity_mps,
  float64 steering_angle_rad,
  float64 wheelbase_m)
{
  if (!IsFinite(linear_velocity_mps) || !IsFinite(steering_angle_rad) ||
    !IsFinite(wheelbase_m) || wheelbase_m <= 0.0)
  {
    throw std::invalid_argument("invalid bicycle model input");
  }
  return linear_velocity_mps / wheelbase_m * std::tan(steering_angle_rad);
}

std::string_view PlanningStatusMessage(PlanningStatus status) noexcept
{
  switch (status) {
    case PlanningStatus::kPlanned:
      return "planned";
    case PlanningStatus::kInvalidReference:
      return "invalid reference path";
    case PlanningStatus::kNoSafePath:
      return "no collision-free path";
  }
  return "unknown planning status";
}

std::string_view TrackPathRoleName(TrackPathRole role) noexcept
{
  switch (role) {
    case TrackPathRole::kNone:
      return "none";
    case TrackPathRole::kTrackCenter:
      return "track_center";
    case TrackPathRole::kLeftLaneCenter:
      return "left_lane_center";
    case TrackPathRole::kRightLaneCenter:
      return "right_lane_center";
    case TrackPathRole::kLeftTrackBoundary:
      return "left_track_boundary";
    case TrackPathRole::kRightTrackBoundary:
      return "right_track_boundary";
    case TrackPathRole::kLeftEmergencyLimit:
      return "left_emergency_limit";
    case TrackPathRole::kRightEmergencyLimit:
      return "right_emergency_limit";
  }
  return "unknown_track_path_role";
}

std::string_view ControlStatusMessage(ControlStatus status) noexcept
{
  switch (status) {
    case ControlStatus::kTracking:
      return "tracking";
    case ControlStatus::kInvalidLane:
      return "invalid lane result";
    case ControlStatus::kLowConfidence:
      return "low lane confidence";
    case ControlStatus::kInvalidPath:
      return "invalid lane path";
    case ControlStatus::kInvalidCorner:
      return "invalid corner metadata";
    case ControlStatus::kInvalidInput:
      return "invalid control input";
  }
  return "unknown control status";
}
