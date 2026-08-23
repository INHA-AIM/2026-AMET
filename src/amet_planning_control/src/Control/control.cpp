#include "Control/control.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

using namespace std;

namespace
{
ControlCommand StopCommand(ControlStatus status) {ControlCommand c; c.status = status; return c;}
void RequirePositive(float64 v, const char * n) {if (!IsFinite(v) || v <= 0.0) throw std::invalid_argument(std::string(n) + " must be positive");}
void RequireNonNegative(float64 v, const char * n) {if (!IsFinite(v) || v < 0.0) throw std::invalid_argument(std::string(n) + " must be non-negative");}
}  // namespace

// YAML 추종·PD·차량 한계값이 물리적으로 유효한지 시작 전에 검사한다.
void ValidateControlParameters(const ControlParameters & p)
{
  RequirePositive(p.wheelbase_m, "wheelbase_m");
  if (!IsFinite(p.control_point_offset_m)) throw std::invalid_argument("control_point_offset_m must be finite");
  RequireNonNegative(p.cruise_speed_mps, "cruise_speed_mps");
  RequireNonNegative(p.corner_speed_mps, "corner_speed_mps");
  RequireNonNegative(p.corner_slow_distance_m, "corner_slow_distance_m");
  RequirePositive(p.lookahead_min_m, "lookahead_min_m");
  RequirePositive(p.lookahead_max_m, "lookahead_max_m");
  RequireNonNegative(p.lookahead_speed_gain_sec, "lookahead_speed_gain_sec");
  RequirePositive(p.corner_lookahead_m, "corner_lookahead_m");
  RequireNonNegative(p.lateral_kp, "lateral_kp");
  RequireNonNegative(p.lateral_kd, "lateral_kd");
  RequireNonNegative(p.maximum_pd_correction_rad, "maximum_pd_correction_rad");
  RequirePositive(p.maximum_speed_mps, "maximum_speed_mps");
  RequirePositive(p.maximum_steering_angle_rad, "maximum_steering_angle_rad");
  RequirePositive(p.maximum_steering_rate_rps, "maximum_steering_rate_rps");
  RequirePositive(p.maximum_yaw_rate_rps, "maximum_yaw_rate_rps");
  RequirePositive(p.maximum_lateral_acceleration_mps2, "maximum_lateral_acceleration_mps2");
  RequirePositive(p.maximum_acceleration_mps2, "maximum_acceleration_mps2");
  RequirePositive(p.maximum_deceleration_mps2, "maximum_deceleration_mps2");
  if (!IsFinite(p.minimum_confidence) || p.minimum_confidence < 0.0 ||
    p.minimum_confidence > 1.0 || p.lookahead_max_m < p.lookahead_min_m ||
    p.corner_lookahead_m > p.lookahead_max_m) throw std::invalid_argument("invalid control range");
}

// base_link 제어점에서 선택 경로까지의 부호 있는 횡방향 오차를 계산한다.
float64 CalculateCrossTrackError(const PathProjection & p, float64 control_point_x)
{
  return p.tangent_x * p.y - p.tangent_y * (p.x - control_point_x);
}

// lookahead 목표점을 자전거 모델 Pure Pursuit 조향각으로 변환한다.
float64 CalculatePurePursuitSteering(const Point2D & target, float64 control_x, float64 wheelbase)
{
  const float64 x = target.x - control_x;
  const float64 distance_squared = x * x + target.y * target.y;
  return distance_squared <= c_MIN_SEGMENT_LENGTH_SQUARED ? 0.0 :
    std::atan2(2.0 * wheelbase * target.y, distance_squared);
}

// 횡오차와 변화율로 Pure Pursuit에 더할 제한된 PD 보정각을 계산한다.
float64 CalculatePdCorrection(
  float64 error, float64 previous_error, float64 dt, const ControlParameters & p)
{
  return ClampValue(p.lateral_kp * error + p.lateral_kd * (error - previous_error) / dt,
    -p.maximum_pd_correction_rad, p.maximum_pd_correction_rad);
}

// 물리 조향각 ±20도와 서보 최대 각속도를 적용해 조향각을 제한한다.
float64 LimitSteeringCommand(float64 requested, float64 previous, float64 dt, const ControlParameters & p)
{
  const float64 angle = ClampValue(requested, -p.maximum_steering_angle_rad, p.maximum_steering_angle_rad);
  const float64 change = p.maximum_steering_rate_rps * dt;
  return ClampValue(angle, previous - change, previous + change);
}

// 코너·횡가속도·가감속 한계를 적용해 이번 주기의 전진 속도를 계산한다.
float64 CalculateSpeedCommand(
  const PlanningLane & lane, float64 steering, float64 previous_speed,
  float64 dt, const ControlParameters & p)
{
  float64 desired = std::min(p.cruise_speed_mps, p.maximum_speed_mps);
  if (lane.has_corner && lane.distance_to_corner_m <= p.corner_slow_distance_m) desired = std::min(desired, p.corner_speed_mps);
  const float64 curvature = std::tan(steering) / p.wheelbase_m;
  if (std::abs(curvature) > c_MIN_CURVATURE) desired = std::min(desired, std::sqrt(p.maximum_lateral_acceleration_mps2 / std::abs(curvature)));
  previous_speed = ClampValue(previous_speed, 0.0, p.maximum_speed_mps);
  return ClampValue(desired,
    std::max(0.0, previous_speed - p.maximum_deceleration_mps2 * dt),
    std::min(p.maximum_speed_mps, previous_speed + p.maximum_acceleration_mps2 * dt));
}

// 선택 경로를 Pure Pursuit+PD로 추종해 /cmd_vel용 속도와 yaw rate를 계산한다.
ControlCommand PurePursuitPdControl(
  const PlanningLane & lane, float64 actual_speed, float64 previous_speed,
  float64 previous_steering, float64 previous_error, float64 dt,
  const ControlParameters & p)
{
  if (!lane.valid) return StopCommand(ControlStatus::kInvalidLane);
  if (!IsFinite(lane.confidence) || lane.confidence < p.minimum_confidence) return StopCommand(ControlStatus::kLowConfidence);
  if (!IsFinite(actual_speed) || !IsFinite(dt) || dt <= 0.0 || lane.path.size() < 2U) return StopCommand(ControlStatus::kInvalidInput);
  for (const auto & point : lane.path) if (!IsFinite(point.x) || !IsFinite(point.y)) return StopCommand(ControlStatus::kInvalidPath);
  if (lane.has_corner && (!IsFinite(lane.distance_to_corner_m) || lane.distance_to_corner_m < 0.0)) return StopCommand(ControlStatus::kInvalidCorner);
  const auto projection = FindClosestPathProjection(lane.path, p.control_point_offset_m);
  if (!projection.valid) return StopCommand(ControlStatus::kInvalidPath);
  float64 lookahead = DynamicLookaheadDistance(actual_speed, p.lookahead_min_m, p.lookahead_max_m, p.lookahead_speed_gain_sec);
  if (lane.has_corner && lane.distance_to_corner_m <= p.corner_slow_distance_m) lookahead = std::min(lookahead, p.corner_lookahead_m);
  const auto target = FindLookaheadPathTarget(lane.path, projection, lookahead);
  if (!target.valid) return StopCommand(ControlStatus::kInvalidPath);

  ControlCommand command;
  command.status = ControlStatus::kTracking;
  command.cross_track_error_m = CalculateCrossTrackError(projection, p.control_point_offset_m);
  command.cross_track_error_rate_mps = (command.cross_track_error_m - previous_error) / dt;
  command.lookahead_distance_m = lookahead;
  command.target_point = target.point;
  command.pure_pursuit_steering_rad = CalculatePurePursuitSteering(target.point, p.control_point_offset_m, p.wheelbase_m);
  command.pd_correction_rad = CalculatePdCorrection(command.cross_track_error_m, previous_error, dt, p);
  command.steering_angle_rad = LimitSteeringCommand(command.pure_pursuit_steering_rad + command.pd_correction_rad, previous_steering, dt, p);
  command.linear_velocity_mps = CalculateSpeedCommand(lane, command.steering_angle_rad, previous_speed, dt, p);
  command.angular_velocity_rps = ClampValue(BicycleYawRate(command.linear_velocity_mps, command.steering_angle_rad, p.wheelbase_m), -p.maximum_yaw_rate_rps, p.maximum_yaw_rate_rps);
  return command;
}
