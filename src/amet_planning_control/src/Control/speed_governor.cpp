#include "Control/speed_governor.hpp"

#include <algorithm>
#include <cmath>

namespace
{
constexpr float64 c_MIN_KAPPA = 1.0e-3;
}

float64 SoftMinimum(float64 left, float64 right, float64 softness) noexcept
{
  if (!IsFinite(left)) return right;
  if (!IsFinite(right)) return left;
  if (softness <= 1.0e-6) return std::min(left, right);
  // -s*log(exp(-a/s) + exp(-b/s)) 를 넘침 없이. 최솟값을 빼고 계산한다.
  const float64 smaller = std::min(left, right);
  const float64 gap = std::abs(left - right) / softness;
  if (gap > 30.0) return smaller;      // 차이가 크면 그냥 min
  return smaller - softness * std::log1p(std::exp(-gap));
}

float64 GovernSpeed(
  const SpeedGovernorInput & input, const ControlParameters & control,
  const SpeedGovernorParameters & parameters, SpeedGovernorReport & report) noexcept
{
  const float64 ceiling = std::min(control.maximum_speed_mps,
    std::max(control.cruise_speed_mps, control.maximum_speed_mps));
  report = SpeedGovernorReport{};
  report.curvature_limit_mps = ceiling;
  report.visibility_limit_mps = ceiling;
  report.width_limit_mps = ceiling;
  report.obstacle_limit_mps = ceiling;

  // 1. 곡률. 코리도가 시사하는 것과 지금 조향이 만드는 것 중 급한 쪽을 따른다 —
  //    코리도는 코너를 먼저 알고, 조향은 이미 들어간 코너를 안다.
  const float64 kappa = std::max(std::abs(input.corridor_curvature),
    std::abs(input.steering_curvature));
  if (kappa > c_MIN_KAPPA) {
    report.curvature_limit_mps =
      std::sqrt(control.maximum_lateral_acceleration_mps2 / kappa);
  }

  // 2. 가시거리. 보이는 만큼만 달린다.
  if (parameters.preview_time_sec > 0.0 && input.corridor_reach_m > 0.0) {
    report.visibility_limit_mps = input.corridor_reach_m / parameters.preview_time_sec;
  }

  // 3. 도로폭. 좁으면 준다. 폭을 모르면(0) 걸지 않는다.
  if (input.road_half_width_m > 0.0 && parameters.nominal_road_half_width_m > 0.0) {
    const float64 span = std::max(parameters.nominal_road_half_width_m -
      parameters.minimum_road_half_width_m, 1.0e-3);
    const float64 ratio = std::clamp(
      (input.road_half_width_m - parameters.minimum_road_half_width_m) / span, 0.0, 1.0);
    // 최소 폭에서도 기어가지는 않는다 — 하한 속도까지만 내린다.
    const float64 floor_speed = std::max(control.minimum_speed_mps, 0.05);
    report.width_limit_mps = floor_speed + ratio * (ceiling - floor_speed);
  }

  // 4. 장애물. 가까울수록 준다.
  if (input.obstacle_distance_m > 0.0 && parameters.obstacle_slow_distance_m > 0.0) {
    const float64 ratio = std::clamp(
      input.obstacle_distance_m / parameters.obstacle_slow_distance_m, 0.0, 1.0);
    const float64 floor_speed = std::max(control.minimum_speed_mps, 0.05);
    report.obstacle_limit_mps = floor_speed + ratio * (ceiling - floor_speed);
  }

  float64 blended = ceiling;
  for (const float64 limit : {report.curvature_limit_mps, report.visibility_limit_mps,
      report.width_limit_mps, report.obstacle_limit_mps})
  {
    blended = SoftMinimum(blended, limit, parameters.blend_softness_mps);
  }
  report.blended_mps = blended;

  // 하한은 순항을 넘지 않는다 — 넘으면 감속이 무의미해진다.
  const float64 floor_speed = std::min(control.minimum_speed_mps, control.cruise_speed_mps);
  return std::clamp(std::max(blended, floor_speed), 0.0, control.maximum_speed_mps);
}
