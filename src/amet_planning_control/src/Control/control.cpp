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
}  // namespace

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
  if (!IsFinite(p.minimum_confidence) || p.minimum_confidence < 0.0 || p.minimum_confidence > 1.0 ||
    p.gain_speed_max_mps <= p.gain_speed_min_mps || p.lookahead_max_m < p.lookahead_min_m ||
    p.corner_lookahead_m > p.lookahead_max_m) throw invalid_argument("invalid control range");
}

// 선택된 회피 경로를 리팩터링 전 Advanced Stanley 방식으로 추종해 속도와 조향 명령을 계산한다.
ControlCommand AdvancedStanleyControl(
  const PlanningLane & lane, float64 actual_speed, float64 previous_speed,
  float64 previous_steering, float64 dt, const ControlParameters & p,
  const SpeedGovernorParameters * governor, const SpeedGovernorInput * situation,
  SpeedGovernorReport * governor_report)
{
  if (!lane.valid) return StopCommand(ControlStatus::kInvalidLane);
  if (!IsFinite(lane.confidence) || lane.confidence < p.minimum_confidence) return StopCommand(ControlStatus::kLowConfidence);
  if (!IsFinite(actual_speed) || !IsFinite(dt) || dt <= 0.0 || lane.path.size() < 2U) return StopCommand(ControlStatus::kInvalidInput);
  for (const auto & point : lane.path) if (!IsFinite(point.x) || !IsFinite(point.y)) return StopCommand(ControlStatus::kInvalidPath);
  if (lane.has_corner && (!IsFinite(lane.distance_to_corner_m) || lane.distance_to_corner_m < 0.0)) return StopCommand(ControlStatus::kInvalidCorner);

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
  float64 requested = ClampValue(command.heading_error_rad + lateral_correction,
    -p.maximum_steering_angle_rad, p.maximum_steering_angle_rad);
  if (!IsFinite(previous_steering)) previous_steering = 0.0;
  const float64 maximum_change = p.maximum_steering_rate_rps * dt;
  command.steering_angle_rad = ClampValue(requested,
    previous_steering - maximum_change, previous_steering + maximum_change);

  const float64 curvature = tan(command.steering_angle_rad) / p.wheelbase_m;
  float64 desired_speed = 0.0;
  if (governor != nullptr && situation != nullptr && governor->enable) {
    // 조절기가 켜져 있으면 순항이 아니라 **상한까지** 쓸 수 있다. 랩타임은
    // 어려운 곳이 아니라 쉬운 곳에서 번다.
    SpeedGovernorInput filled = *situation;
    filled.steering_curvature = abs(curvature);
    SpeedGovernorReport report;
    desired_speed = GovernSpeed(filled, p, *governor, report);
    if (governor_report != nullptr) *governor_report = report;
    if (lane.has_corner && lane.distance_to_corner_m <= p.corner_slow_distance_m) {
      desired_speed = SoftMinimum(desired_speed, p.corner_speed_mps,
        governor->blend_softness_mps);
    }
  } else {
    desired_speed = min(p.cruise_speed_mps, p.maximum_speed_mps);
    if (lane.has_corner && lane.distance_to_corner_m <= p.corner_slow_distance_m) desired_speed = min(desired_speed, p.corner_speed_mps);
    if (abs(curvature) > c_MIN_CURVATURE) desired_speed = min(desired_speed,
      sqrt(p.maximum_lateral_acceleration_mps2 / abs(curvature)));
  }
  // 감속의 하한. 순항보다 크게 두면 의미가 없으므로 순항으로 자른다. 부드러움은
  // 아래 가감속 제한이 이미 만든다 — 하한은 "얼마나 느려질 수 있나"만 정한다.
  desired_speed = max(desired_speed, min(p.minimum_speed_mps, p.cruise_speed_mps));
  if (!IsFinite(previous_speed)) previous_speed = 0.0;
  previous_speed = ClampValue(previous_speed, 0.0, p.maximum_speed_mps);
  command.linear_velocity_mps = ClampValue(desired_speed,
    max(0.0, previous_speed - p.maximum_deceleration_mps2 * dt),
    min(p.maximum_speed_mps, previous_speed + p.maximum_acceleration_mps2 * dt));
  command.angular_velocity_rps = ClampValue(BicycleYawRate(command.linear_velocity_mps,
    command.steering_angle_rad, p.wheelbase_m), -p.maximum_yaw_rate_rps, p.maximum_yaw_rate_rps);
  if (!IsFinite(command.linear_velocity_mps) || !IsFinite(command.angular_velocity_rps) ||
    !IsFinite(command.steering_angle_rad)) return StopCommand(ControlStatus::kInvalidInput);
  return command;
}
