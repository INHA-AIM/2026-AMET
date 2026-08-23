#include "Control/control.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace amet_control
{
namespace
{

ControlCommand StopCommand(ControlStatus status)
{
  ControlCommand command;
  command.status = status;
  return command;
}

void RequirePositive(float64 value, const char * name)
{
  if (!IsFinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be finite and positive");
  }
}

void RequireNonNegative(float64 value, const char * name)
{
  if (!IsFinite(value) || value < 0.0) {
    throw std::invalid_argument(std::string(name) + " must be finite and non-negative");
  }
}

}  // namespace

void ValidateControlParameters(const ControlParameters & parameters)
{
  RequirePositive(parameters.wheelbase_m, "wheelbase_m");
  RequireNonNegative(parameters.control_point_offset_m, "control_point_offset_m");
  RequireNonNegative(parameters.cruise_speed_mps, "cruise_speed_mps");
  RequireNonNegative(parameters.corner_speed_mps, "corner_speed_mps");
  RequireNonNegative(parameters.corner_slow_distance_m, "corner_slow_distance_m");
  RequirePositive(parameters.lookahead_min_m, "lookahead_min_m");
  RequirePositive(parameters.lookahead_max_m, "lookahead_max_m");
  RequireNonNegative(parameters.lookahead_speed_gain_sec, "lookahead_speed_gain_sec");
  RequirePositive(parameters.corner_lookahead_m, "corner_lookahead_m");
  RequirePositive(parameters.corner_shortcut_lookahead_m, "corner_shortcut_lookahead_m");
  RequireNonNegative(
    parameters.corner_shortcut_stanley_gain_scale,
    "corner_shortcut_stanley_gain_scale");
  RequireNonNegative(parameters.stanley_gain_low_speed, "stanley_gain_low_speed");
  RequireNonNegative(parameters.stanley_gain_high_speed, "stanley_gain_high_speed");
  RequireNonNegative(parameters.gain_speed_min_mps, "gain_speed_min_mps");
  RequirePositive(parameters.gain_speed_max_mps, "gain_speed_max_mps");
  RequirePositive(parameters.stanley_softening_mps, "stanley_softening_mps");
  RequirePositive(parameters.maximum_speed_mps, "maximum_speed_mps");
  RequirePositive(parameters.maximum_steering_angle_rad, "maximum_steering_angle_rad");
  RequirePositive(parameters.maximum_steering_rate_rps, "maximum_steering_rate_rps");
  RequirePositive(parameters.maximum_yaw_rate_rps, "maximum_yaw_rate_rps");
  RequirePositive(
    parameters.maximum_lateral_acceleration_mps2,
    "maximum_lateral_acceleration_mps2");
  RequirePositive(parameters.maximum_acceleration_mps2, "maximum_acceleration_mps2");
  RequirePositive(parameters.maximum_deceleration_mps2, "maximum_deceleration_mps2");

  if (!IsFinite(parameters.minimum_confidence) || parameters.minimum_confidence < 0.0 ||
    parameters.minimum_confidence > 1.0)
  {
    throw std::invalid_argument("minimum_confidence must be in [0, 1]");
  }
  if (parameters.gain_speed_max_mps <= parameters.gain_speed_min_mps) {
    throw std::invalid_argument("gain_speed_max_mps must exceed gain_speed_min_mps");
  }
  if (parameters.lookahead_max_m < parameters.lookahead_min_m) {
    throw std::invalid_argument("lookahead_max_m must be at least lookahead_min_m");
  }
  if (parameters.corner_lookahead_m > parameters.lookahead_max_m) {
    throw std::invalid_argument("corner_lookahead_m must not exceed lookahead_max_m");
  }
  if (parameters.corner_shortcut_stanley_gain_scale > 1.0) {
    throw std::invalid_argument("corner_shortcut_stanley_gain_scale must be in [0, 1]");
  }
}

ControlCommand AdvancedStanleyControl(
  const PlanningLane & lane,
  float64 actual_speed_mps,
  float64 previous_speed_command_mps,
  float64 previous_steering_angle_rad,
  float64 dt_sec,
  const ControlParameters & parameters)
{
  if (!lane.valid) {
    return StopCommand(ControlStatus::kInvalidLane);
  }
  if (!IsFinite(lane.confidence) || lane.confidence < parameters.minimum_confidence) {
    return StopCommand(ControlStatus::kLowConfidence);
  }
  if (!IsFinite(actual_speed_mps) || !IsFinite(dt_sec) || dt_sec <= 0.0 ||
    !IsFinite(lane.heading_rad))
  {
    return StopCommand(ControlStatus::kInvalidInput);
  }
  if (lane.path.size() < 2) {
    return StopCommand(ControlStatus::kInvalidPath);
  }
  for (const auto & point : lane.path) {
    if (!IsFinite(point.x) || !IsFinite(point.y)) {
      return StopCommand(ControlStatus::kInvalidPath);
    }
  }
  if (lane.has_corner &&
    (!IsFinite(lane.distance_to_corner_m) || lane.distance_to_corner_m < 0.0))
  {
    return StopCommand(ControlStatus::kInvalidCorner);
  }

  const PathProjection projection = FindClosestPathProjection(
    lane.path, parameters.control_point_offset_m);
  if (!projection.valid) {
    return StopCommand(ControlStatus::kInvalidPath);
  }

  float64 lookahead_distance = DynamicLookaheadDistance(
    actual_speed_mps,
    parameters.lookahead_min_m,
    parameters.lookahead_max_m,
    parameters.lookahead_speed_gain_sec);
  const bool corner_active =
    lane.has_corner && lane.distance_to_corner_m <= parameters.corner_slow_distance_m;
  if (corner_active) {
    if (parameters.enable_corner_shortcut) {
      lookahead_distance = parameters.corner_shortcut_lookahead_m;
    } else {
      lookahead_distance = std::min(lookahead_distance, parameters.corner_lookahead_m);
    }
  }
  const PathTarget target = FindLookaheadPathTarget(lane.path, projection, lookahead_distance);
  if (!target.valid) {
    return StopCommand(ControlStatus::kInvalidPath);
  }

  ControlCommand command;
  command.status = ControlStatus::kTracking;
  command.cross_track_error_m =
    projection.tangent_x * projection.y -
    projection.tangent_y * (projection.x - parameters.control_point_offset_m);
  command.lookahead_distance_m = lookahead_distance;
  command.target_point = target.point;
  if (corner_active && parameters.enable_corner_shortcut) {
    command.heading_error_rad = NormalizeAngle(std::atan2(
      target.point.y,
      target.point.x - parameters.control_point_offset_m));
  } else {
    command.heading_error_rad = NormalizeAngle(std::atan2(target.tangent_y, target.tangent_x));
  }
  command.stanley_gain = InterpolateStanleyGain(
    actual_speed_mps,
    parameters.gain_speed_min_mps,
    parameters.gain_speed_max_mps,
    parameters.stanley_gain_low_speed,
    parameters.stanley_gain_high_speed);
  if (corner_active && parameters.enable_corner_shortcut) {
    command.stanley_gain *= parameters.corner_shortcut_stanley_gain_scale;
  }

  const float64 lateral_correction = std::atan2(
    command.stanley_gain * command.cross_track_error_m,
    std::abs(actual_speed_mps) + parameters.stanley_softening_mps);
  float64 requested_steering = ClampValue(
    command.heading_error_rad + lateral_correction,
    -parameters.maximum_steering_angle_rad,
    parameters.maximum_steering_angle_rad);

  if (!IsFinite(previous_steering_angle_rad)) {
    previous_steering_angle_rad = 0.0;
  }
  const float64 maximum_steering_change = parameters.maximum_steering_rate_rps * dt_sec;
  requested_steering = ClampValue(
    requested_steering,
    previous_steering_angle_rad - maximum_steering_change,
    previous_steering_angle_rad + maximum_steering_change);
  command.steering_angle_rad = requested_steering;

  float64 desired_speed = std::min(
    parameters.cruise_speed_mps, parameters.maximum_speed_mps);
  if (corner_active) {
    desired_speed = std::min(desired_speed, parameters.corner_speed_mps);
  }

  const float64 curvature = std::tan(command.steering_angle_rad) / parameters.wheelbase_m;
  if (std::abs(curvature) > c_MIN_CURVATURE) {
    desired_speed = std::min(
      desired_speed,
      std::sqrt(parameters.maximum_lateral_acceleration_mps2 / std::abs(curvature)));
  }

  if (!IsFinite(previous_speed_command_mps)) {
    previous_speed_command_mps = 0.0;
  }
  previous_speed_command_mps = ClampValue(
    previous_speed_command_mps, 0.0, parameters.maximum_speed_mps);
  command.linear_velocity_mps = ClampValue(
    desired_speed,
    std::max(
      0.0,
      previous_speed_command_mps - parameters.maximum_deceleration_mps2 * dt_sec),
    std::min(
      parameters.maximum_speed_mps,
      previous_speed_command_mps + parameters.maximum_acceleration_mps2 * dt_sec));
  command.angular_velocity_rps = ClampValue(
    BicycleYawRate(
      command.linear_velocity_mps,
      command.steering_angle_rad,
      parameters.wheelbase_m),
    -parameters.maximum_yaw_rate_rps,
    parameters.maximum_yaw_rate_rps);

  if (!IsFinite(command.linear_velocity_mps) || !IsFinite(command.angular_velocity_rps) ||
    !IsFinite(command.steering_angle_rad))
  {
    return StopCommand(ControlStatus::kInvalidInput);
  }
  return command;
}

}  // namespace amet_control
