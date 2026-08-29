#include "Control/speed_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

struct CurvatureSample
{
  float64 distance_m{0.0};
  float64 curvature_m_inv{0.0};
};

float64 TriangleCurvature(const Point2D & a, const Point2D & b, const Point2D & c)
{
  const float64 ab = std::hypot(b.x - a.x, b.y - a.y);
  const float64 bc = std::hypot(c.x - b.x, c.y - b.y);
  const float64 ca = std::hypot(a.x - c.x, a.y - c.y);
  const float64 denominator = ab * bc * ca;
  if (denominator <= 1.0e-9) {return 0.0;}
  const float64 twice_area = std::abs(
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
  return 2.0 * twice_area / denominator;
}

float64 MedianThree(float64 a, float64 b, float64 c)
{
  std::array<float64, 3U> values{a, b, c};
  std::sort(values.begin(), values.end());
  return values[1U];
}

std::vector<CurvatureSample> SmoothedCurvatures(const std::vector<Point2D> & path)
{
  if (path.size() < 3U) {return {};}
  std::vector<float64> arc(path.size(), 0.0);
  for (std::size_t index = 1U; index < path.size(); ++index) {
    arc[index] = arc[index - 1U] + std::hypot(
      path[index].x - path[index - 1U].x,
      path[index].y - path[index - 1U].y);
  }
  std::vector<float64> raw;
  raw.reserve(path.size() - 2U);
  for (std::size_t index = 1U; index + 1U < path.size(); ++index) {
    raw.push_back(TriangleCurvature(path[index - 1U], path[index], path[index + 1U]));
  }
  std::vector<CurvatureSample> result;
  result.reserve(raw.size());
  for (std::size_t index = 0U; index < raw.size(); ++index) {
    const float64 previous = raw[index == 0U ? index : index - 1U];
    const float64 next = raw[index + 1U < raw.size() ? index + 1U : index];
    result.push_back(CurvatureSample{arc[index + 1U], MedianThree(previous, raw[index], next)});
  }
  return result;
}

float64 Percentile90(std::vector<float64> values)
{
  if (values.empty()) {return 0.0;}
  std::sort(values.begin(), values.end());
  const std::size_t index = std::min(values.size() - 1U,
    static_cast<std::size_t>(std::ceil(0.90 * static_cast<float64>(values.size()))) - 1U);
  return values[index];
}

void RequirePositive(float64 value, const char * name)
{
  if (!IsFinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be positive");
  }
}

void RequireNonNegative(float64 value, const char * name)
{
  if (!IsFinite(value) || value < 0.0) {
    throw std::invalid_argument(std::string(name) + " must be non-negative");
  }
}

}  // namespace

void ValidateCurvatureSpeedPlannerParameters(const CurvatureSpeedPlannerParameters & p)
{
  RequireNonNegative(p.preview_min_m, "speed_preview_min_m");
  RequirePositive(p.preview_max_m, "speed_preview_max_m");
  RequirePositive(p.corner_enter_curvature_m_inv, "corner_enter_curvature_m_inv");
  RequireNonNegative(p.corner_exit_curvature_m_inv, "corner_exit_curvature_m_inv");
  RequirePositive(p.planned_lateral_acceleration_mps2,
    "planned_lateral_acceleration_mps2");
  RequireNonNegative(p.approach_buffer_m, "corner_approach_buffer_m");
  if (p.preview_max_m <= p.preview_min_m ||
    p.corner_exit_curvature_m_inv >= p.corner_enter_curvature_m_inv ||
    p.corner_enter_confirm_frames < 1U || p.corner_exit_confirm_frames < 1U)
  {
    throw std::invalid_argument("invalid curvature speed planner range");
  }
}

CurvatureSpeedPlan CurvatureSpeedPlanner::Update(
  const PlanningLane & lane, float64 actual_speed_mps,
  const ControlParameters & control, const CurvatureSpeedPlannerParameters & p)
{
  CurvatureSpeedPlan plan;
  if (!lane.valid || lane.path.size() < 2U || !IsFinite(actual_speed_mps)) {return plan;}
  plan.valid = true;
  plan.enabled = p.enable;
  plan.speed_limit_mps = std::min(control.cruise_speed_mps, control.maximum_speed_mps);
  plan.curve_speed_mps = plan.speed_limit_mps;
  if (!p.enable) {return plan;}
  if (lane.path.size() < 3U) {
    plan.valid = false;
    return plan;
  }

  const auto samples = SmoothedCurvatures(lane.path);
  std::vector<float64> preview_curvatures;
  for (const auto & sample : samples) {
    if (sample.distance_m >= p.preview_min_m && sample.distance_m <= p.preview_max_m) {
      preview_curvatures.push_back(sample.curvature_m_inv);
    }
  }
  plan.robust_curvature_m_inv = Percentile90(preview_curvatures);

  const bool new_frame = !has_frame_sequence_ || lane.frame_sequence != last_frame_sequence_;
  if (new_frame) {
    has_frame_sequence_ = true;
    last_frame_sequence_ = lane.frame_sequence;
    if (!corner_active_) {
      exit_confirm_count_ = 0U;
      if (plan.robust_curvature_m_inv >= p.corner_enter_curvature_m_inv) {
        ++enter_confirm_count_;
        if (enter_confirm_count_ >= p.corner_enter_confirm_frames) {
          corner_active_ = true;
          enter_confirm_count_ = 0U;
        }
      } else {
        enter_confirm_count_ = 0U;
      }
    } else {
      enter_confirm_count_ = 0U;
      if (plan.robust_curvature_m_inv <= p.corner_exit_curvature_m_inv) {
        ++exit_confirm_count_;
        if (exit_confirm_count_ >= p.corner_exit_confirm_frames) {
          corner_active_ = false;
          exit_confirm_count_ = 0U;
        }
      } else {
        exit_confirm_count_ = 0U;
      }
    }
  }
  plan.corner_active = corner_active_;

  // 첫 확인 프레임부터 미리 감속은 시작하되, corner_active 상태 표시는 독립
  // 프레임 확인 뒤에만 바뀐다. 상태 안정성을 위해 안전 반응을 늦추지 않는다.
  const bool curvature_candidate =
    plan.robust_curvature_m_inv >= p.corner_enter_curvature_m_inv;
  if (!corner_active_ && !curvature_candidate) {return plan;}

  const float64 effective_curvature = std::max(
    plan.robust_curvature_m_inv,
    corner_active_ ? p.corner_exit_curvature_m_inv : p.corner_enter_curvature_m_inv);
  float64 first_corner_distance = std::numeric_limits<float64>::infinity();
  const float64 distance_threshold = corner_active_ ?
    p.corner_exit_curvature_m_inv : p.corner_enter_curvature_m_inv;
  for (const auto & sample : samples) {
    if (sample.distance_m > p.preview_max_m) {continue;}
    if (sample.curvature_m_inv >= distance_threshold) {
      // preview_min은 anchor 주변 곡률을 신뢰하지 않는 길이이지, 차량과
      // 코너 사이에 실제로 존재하는 제동거리로 세면 안 된다.
      first_corner_distance = std::max(0.0, sample.distance_m - p.preview_min_m);
      break;
    }
  }
  if (!IsFinite(first_corner_distance)) {first_corner_distance = 0.0;}
  plan.corner_distance_m = first_corner_distance;
  plan.curve_speed_mps = std::sqrt(
    p.planned_lateral_acceleration_mps2 / effective_curvature);
  const float64 braking_distance = std::max(
    0.0, first_corner_distance - p.approach_buffer_m);
  const float64 approach_speed = std::sqrt(
    plan.curve_speed_mps * plan.curve_speed_mps +
    2.0 * control.maximum_deceleration_mps2 * braking_distance);
  plan.speed_limit_mps = std::min(plan.speed_limit_mps, approach_speed);
  plan.speed_limit_mps = std::max(
    plan.speed_limit_mps,
    std::min(control.minimum_speed_mps, control.cruise_speed_mps));
  plan.limited_by_curvature = plan.speed_limit_mps + 1.0e-6 <
    std::min(control.cruise_speed_mps, control.maximum_speed_mps);
  return plan;
}

void CurvatureSpeedPlanner::Reset() noexcept
{
  corner_active_ = false;
  enter_confirm_count_ = 0U;
  exit_confirm_count_ = 0U;
  last_frame_sequence_ = 0U;
  has_frame_sequence_ = false;
}
