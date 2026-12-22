#include "Control/control.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

using namespace std;

namespace
{
ControlCommand StopCommand(ControlStatus status) {ControlCommand c; c.status = status; return c;}
void RequirePositive(float64 v, const char * n) {if (!IsFinite(v) || v <= 0.0) throw invalid_argument(string(n) + " must be positive");}
void RequireNonNegative(float64 v, const char * n) {if (!IsFinite(v) || v < 0.0) throw invalid_argument(string(n) + " must be non-negative");}

bool ValidateLaneInput(
  const PlanningLane & lane, float64 actual_speed, float64 dt,
  const ControlParameters & p, ControlCommand & failure)
{
  if (!lane.valid) {failure = StopCommand(ControlStatus::kInvalidLane); return false;}
  if (!IsFinite(lane.confidence) || lane.confidence < p.minimum_confidence) {
    failure = StopCommand(ControlStatus::kLowConfidence); return false;
  }
  if (!IsFinite(actual_speed) || !IsFinite(dt) || dt <= 0.0 || lane.path.size() < 2U) {
    failure = StopCommand(ControlStatus::kInvalidInput); return false;
  }
  for (const auto & point : lane.path) {
    if (!IsFinite(point.x) || !IsFinite(point.y)) {
      failure = StopCommand(ControlStatus::kInvalidPath); return false;
    }
  }
  if (lane.has_corner &&
    (!IsFinite(lane.distance_to_corner_m) || lane.distance_to_corner_m < 0.0))
  {
    failure = StopCommand(ControlStatus::kInvalidCorner); return false;
  }
  return true;
}

float64 ApplySteeringLimits(
  float64 requested_steering, float64 previous_steering, float64 dt,
  const ControlParameters & p)
{
  requested_steering = ClampValue(requested_steering,
    -p.maximum_steering_angle_rad, p.maximum_steering_angle_rad);
  if (!IsFinite(previous_steering)) {previous_steering = 0.0;}
  const float64 maximum_change = p.maximum_steering_rate_rps * dt;
  return ClampValue(requested_steering,
    previous_steering - maximum_change, previous_steering + maximum_change);
}

void ApplyCommonLimits(
  ControlCommand & command, const PlanningLane & lane, float64 previous_speed,
  float64 previous_steering, float64 dt, const ControlParameters & p,
  float64 requested_steering, float64 planned_speed_limit_mps)
{
  command.steering_angle_rad = ApplySteeringLimits(
    requested_steering, previous_steering, dt, p);

  float64 desired_speed = min(p.cruise_speed_mps, p.maximum_speed_mps);
  const bool has_forward_plan =
    IsFinite(planned_speed_limit_mps) && planned_speed_limit_mps >= 0.0;
  if (has_forward_plan) {
    desired_speed = min(desired_speed, planned_speed_limit_mps);
  } else if (lane.has_corner && lane.distance_to_corner_m <= p.corner_slow_distance_m) {
    desired_speed = min(desired_speed, p.corner_speed_mps);
  }
  const float64 curvature = tan(command.steering_angle_rad) / p.wheelbase_m;
  if (abs(curvature) > c_MIN_CURVATURE) {
    desired_speed = min(desired_speed,
      sqrt(p.maximum_lateral_acceleration_mps2 / abs(curvature)));
  }
  desired_speed = max(desired_speed, min(p.minimum_speed_mps, p.cruise_speed_mps));
  if (!IsFinite(previous_speed)) {previous_speed = 0.0;}
  previous_speed = ClampValue(previous_speed, 0.0, p.maximum_speed_mps);
  command.linear_velocity_mps = ClampValue(desired_speed,
    max(0.0, previous_speed - p.maximum_deceleration_mps2 * dt),
    min(p.maximum_speed_mps, previous_speed + p.maximum_acceleration_mps2 * dt));
  command.angular_velocity_rps = ClampValue(BicycleYawRate(command.linear_velocity_mps,
    command.steering_angle_rad, p.wheelbase_m),
    -p.maximum_yaw_rate_rps, p.maximum_yaw_rate_rps);
}
}  // namespace

ControllerMode ParseControllerMode(std::string_view value)
{
  if (value == "stanley") {return ControllerMode::kStanley;}
  if (value == "pure_pursuit" || value == "pp") {return ControllerMode::kPurePursuit;}
  throw invalid_argument("controller_mode must be stanley or pure_pursuit");
}

const char * ControllerModeName(ControllerMode mode) noexcept
{
  return mode == ControllerMode::kPurePursuit ? "pure_pursuit" : "stanley";
}

// YAML의 Stanley·속도·차량 제한값이 물리적으로 유효한지 시작 전에 검사한다.
void ValidateControlParameters(const ControlParameters & p)
{
  RequirePositive(p.wheelbase_m, "wheelbase_m");
  if (!IsFinite(p.control_point_offset_m)) throw invalid_argument("control_point_offset_m must be finite");
  RequireNonNegative(p.cruise_speed_mps, "cruise_speed_mps");
  RequireNonNegative(p.corner_speed_mps, "corner_speed_mps");
  RequireNonNegative(p.minimum_speed_mps, "minimum_speed_mps");
  RequireNonNegative(p.corner_slow_distance_m, "corner_slow_distance_m");
  RequirePositive(p.lookahead_min_m, "lookahead_min_m");
  RequirePositive(p.lookahead_max_m, "lookahead_max_m");
  RequireNonNegative(p.lookahead_speed_gain_sec, "lookahead_speed_gain_sec");
  RequirePositive(p.corner_lookahead_m, "corner_lookahead_m");
  RequirePositive(p.pure_pursuit_lookahead_min_m, "pure_pursuit_lookahead_min_m");
  RequirePositive(p.pure_pursuit_lookahead_max_m, "pure_pursuit_lookahead_max_m");
  RequireNonNegative(
    p.pure_pursuit_lookahead_speed_gain_sec, "pure_pursuit_lookahead_speed_gain_sec");
  RequireNonNegative(p.stanley_gain_low_speed, "stanley_gain_low_speed");
  RequireNonNegative(p.stanley_gain_high_speed, "stanley_gain_high_speed");
  RequireNonNegative(p.gain_speed_min_mps, "gain_speed_min_mps");
  RequirePositive(p.gain_speed_max_mps, "gain_speed_max_mps");
  RequirePositive(p.stanley_softening_mps, "stanley_softening_mps");
  RequirePositive(p.maximum_speed_mps, "maximum_speed_mps");
  RequirePositive(p.maximum_steering_angle_rad, "maximum_steering_angle_rad");
  RequirePositive(p.maximum_steering_rate_rps, "maximum_steering_rate_rps");
  RequirePositive(p.maximum_yaw_rate_rps, "maximum_yaw_rate_rps");
  RequirePositive(p.maximum_lateral_acceleration_mps2, "maximum_lateral_acceleration_mps2");
  RequirePositive(p.maximum_acceleration_mps2, "maximum_acceleration_mps2");
  RequirePositive(p.maximum_deceleration_mps2, "maximum_deceleration_mps2");
  RequirePositive(p.five_line_recovery_lookahead_m, "five_line_recovery_lookahead_m");
  if (!IsFinite(p.minimum_confidence) || p.minimum_confidence < 0.0 || p.minimum_confidence > 1.0 ||
    p.gain_speed_max_mps <= p.gain_speed_min_mps || p.lookahead_max_m < p.lookahead_min_m ||
    p.corner_lookahead_m > p.lookahead_max_m ||
    p.pure_pursuit_lookahead_max_m < p.pure_pursuit_lookahead_min_m ||
    !IsFinite(p.five_line_recovery_blend_ratio) ||
    p.five_line_recovery_blend_ratio < 0.0 || p.five_line_recovery_blend_ratio > 1.0)
  {
    throw invalid_argument("invalid control range");
  }
}

// 선택된 회피 경로를 리팩터링 전 Advanced Stanley 방식으로 추종해 속도와 조향 명령을 계산한다.
ControlCommand AdvancedStanleyControl(
  const PlanningLane & lane, float64 actual_speed, float64 previous_speed,
  float64 previous_steering, float64 dt, const ControlParameters & p,
  float64 planned_speed_limit_mps)
{
  ControlCommand failure;
  if (!ValidateLaneInput(lane, actual_speed, dt, p, failure)) {return failure;}

  const auto projection = FindClosestPathProjection(lane.path, p.control_point_offset_m);
  if (!projection.valid) return StopCommand(ControlStatus::kInvalidPath);
  float64 lookahead = DynamicLookaheadDistance(actual_speed, p.lookahead_min_m, p.lookahead_max_m, p.lookahead_speed_gain_sec);
  if (lane.has_corner && lane.distance_to_corner_m <= p.corner_slow_distance_m) lookahead = min(lookahead, p.corner_lookahead_m);
  const auto target = FindLookaheadPathTarget(lane.path, projection, lookahead);
  if (!target.valid) return StopCommand(ControlStatus::kInvalidPath);

  ControlCommand command;
  command.status = ControlStatus::kTracking;
  command.cross_track_error_m = projection.tangent_x * projection.y - projection.tangent_y * (projection.x - p.control_point_offset_m);
  command.lookahead_distance_m = lookahead;
  command.target_point = target.point;
  command.heading_error_rad = NormalizeAngle(atan2(target.tangent_y, target.tangent_x));
  command.stanley_gain = InterpolateStanleyGain(actual_speed, p.gain_speed_min_mps,
    p.gain_speed_max_mps, p.stanley_gain_low_speed, p.stanley_gain_high_speed);
  const float64 lateral_correction = atan2(command.stanley_gain * command.cross_track_error_m,
    abs(actual_speed) + p.stanley_softening_mps);
  ApplyCommonLimits(command, lane, previous_speed, previous_steering, dt, p,
    command.heading_error_rad + lateral_correction, planned_speed_limit_mps);
  if (!IsFinite(command.linear_velocity_mps) || !IsFinite(command.angular_velocity_rps) ||
    !IsFinite(command.steering_angle_rad)) return StopCommand(ControlStatus::kInvalidInput);
  return command;
}

ControlCommand FiveLineDirectionalRecoveryControl(
  const PlanningLane & sparse_lane, float64 previous_steering,
  float64 dt, float64 recovery_speed, const ControlParameters & p)
{
  ControlCommand failure;
  if (!ValidateLaneInput(sparse_lane, 0.0, dt, p, failure) ||
    !IsFinite(recovery_speed) || recovery_speed < 0.0)
  {
    return failure;
  }
  const auto projection = FindClosestPathProjection(
    sparse_lane.path, p.control_point_offset_m);
  if (!projection.valid) {return StopCommand(ControlStatus::kInvalidPath);}
  const auto target = FindLookaheadPathTarget(
    sparse_lane.path, projection, p.five_line_recovery_lookahead_m);
  if (!target.valid) {return StopCommand(ControlStatus::kInvalidPath);}

  const float64 target_x = target.point.x - p.control_point_offset_m;
  const float64 target_y = target.point.y;
  const float64 distance_squared = target_x * target_x + target_y * target_y;
  // 후방점이나 차축 바로 옆 점으로 조향을 뒤집지 않는다.
  if (target_x <= 0.05 || distance_squared <= 1.0e-8) {
    return StopCommand(ControlStatus::kInvalidPath);
  }
  if (!IsFinite(previous_steering)) {previous_steering = 0.0;}
  const float64 pursuit_curvature = 2.0 * target_y / distance_squared;
  const float64 sparse_steering = std::atan(p.wheelbase_m * pursuit_curvature);
  const float64 requested_steering =
    (1.0 - p.five_line_recovery_blend_ratio) * previous_steering +
    p.five_line_recovery_blend_ratio * sparse_steering;

  ControlCommand command;
  command.status = ControlStatus::kTracking;
  command.target_point = target.point;
  command.lookahead_distance_m = p.five_line_recovery_lookahead_m;
  command.heading_error_rad = NormalizeAngle(std::atan2(target_y, target_x));
  command.steering_angle_rad = ApplySteeringLimits(
    requested_steering, previous_steering, dt, p);
  command.linear_velocity_mps = std::min(recovery_speed, p.maximum_speed_mps);
  command.angular_velocity_rps = ClampValue(
    BicycleYawRate(command.linear_velocity_mps, command.steering_angle_rad, p.wheelbase_m),
    -p.maximum_yaw_rate_rps, p.maximum_yaw_rate_rps);
  if (!IsFinite(command.angular_velocity_rps) || !IsFinite(command.steering_angle_rad)) {
    return StopCommand(ControlStatus::kInvalidInput);
  }
  return command;
}

ControlCommand AdaptivePurePursuitControl(
  const PlanningLane & lane, float64 actual_speed, float64 previous_speed,
  float64 previous_steering, float64 dt, const ControlParameters & p,
  float64 planned_speed_limit_mps)
{
  ControlCommand failure;
  if (!ValidateLaneInput(lane, actual_speed, dt, p, failure)) {return failure;}
  const auto projection = FindClosestPathProjection(lane.path, p.control_point_offset_m);
  if (!projection.valid) {return StopCommand(ControlStatus::kInvalidPath);}
  const float64 lookahead = DynamicLookaheadDistance(actual_speed,
    p.pure_pursuit_lookahead_min_m, p.pure_pursuit_lookahead_max_m,
    p.pure_pursuit_lookahead_speed_gain_sec);
  const auto target = FindLookaheadPathTarget(lane.path, projection, lookahead);
  if (!target.valid) {return StopCommand(ControlStatus::kInvalidPath);}

  ControlCommand command;
  command.status = ControlStatus::kTracking;
  command.lookahead_distance_m = lookahead;
  command.target_point = target.point;
  command.cross_track_error_m =
    projection.tangent_x * projection.y -
    projection.tangent_y * (projection.x - p.control_point_offset_m);
  const float64 target_x = target.point.x - p.control_point_offset_m;
  const float64 target_y = target.point.y;
  const float64 target_distance_squared = target_x * target_x + target_y * target_y;
  if (target_distance_squared <= 1.0e-8) {
    return StopCommand(ControlStatus::kInvalidPath);
  }
  command.heading_error_rad = NormalizeAngle(atan2(target_y, target_x));
  const float64 pursuit_curvature = 2.0 * target_y / target_distance_squared;
  const float64 requested_steering = atan(p.wheelbase_m * pursuit_curvature);
  ApplyCommonLimits(command, lane, previous_speed, previous_steering, dt, p,
    requested_steering, planned_speed_limit_mps);
  if (!IsFinite(command.linear_velocity_mps) || !IsFinite(command.angular_velocity_rps) ||
    !IsFinite(command.steering_angle_rad))
  {
    return StopCommand(ControlStatus::kInvalidInput);
  }
  return command;
}

ControlCommand TrackingControl(
  ControllerMode mode, const PlanningLane & lane, float64 actual_speed,
  float64 previous_speed, float64 previous_steering, float64 dt,
  const ControlParameters & parameters, float64 planned_speed_limit_mps)
{
  if (mode == ControllerMode::kPurePursuit) {
    return AdaptivePurePursuitControl(
      lane, actual_speed, previous_speed, previous_steering, dt,
      parameters, planned_speed_limit_mps);
  }
  return AdvancedStanleyControl(
    lane, actual_speed, previous_speed, previous_steering, dt,
    parameters, planned_speed_limit_mps);
}
