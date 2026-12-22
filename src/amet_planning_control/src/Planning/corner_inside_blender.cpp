#include "Planning/corner_inside_blender.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "Planning/avoidance_latch.hpp"
#include "Planning/planning.hpp"

namespace
{

float64 SmoothStep(float64 value) noexcept
{
  const float64 t = std::clamp(value, 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

float64 SignedCurvature(
  const Point2D & a, const Point2D & b, const Point2D & c) noexcept
{
  const float64 ab = std::hypot(b.x - a.x, b.y - a.y);
  const float64 bc = std::hypot(c.x - b.x, c.y - b.y);
  const float64 ac = std::hypot(c.x - a.x, c.y - a.y);
  const float64 denominator = ab * bc * ac;
  if (denominator <= 1.0e-9) {return 0.0;}
  const float64 cross =
    (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
  return 2.0 * cross / denominator;
}

std::vector<float64> SmoothedSignedCurvature(const std::vector<Point2D> & path)
{
  std::vector<float64> result(path.size(), 0.0);
  if (path.size() < 3U) {return result;}
  std::vector<float64> raw(path.size(), 0.0);
  for (std::size_t index = 1U; index + 1U < path.size(); ++index) {
    raw[index] = SignedCurvature(path[index - 1U], path[index], path[index + 1U]);
  }
  for (std::size_t index = 1U; index + 1U < path.size(); ++index) {
    std::vector<float64> window{
      raw[index == 1U ? index : index - 1U], raw[index],
      raw[index + 1U == path.size() - 1U ? index : index + 1U]};
    std::sort(window.begin(), window.end());
    result[index] = window[1U];
  }
  result.front() = result[1U];
  result.back() = result[path.size() - 2U];
  return result;
}

int RobustTurnSign(
  const std::vector<float64> & curvature, float64 threshold) noexcept
{
  std::vector<float64> strong;
  for (const float64 value : curvature) {
    if (std::abs(value) >= threshold) {strong.push_back(value);}
  }
  if (strong.size() < 2U) {return 0;}
  std::sort(strong.begin(), strong.end(), [](float64 first, float64 second) {
      return std::abs(first) > std::abs(second);
    });
  const std::size_t count = std::max<std::size_t>(2U, (strong.size() + 3U) / 4U);
  float64 total = 0.0;
  for (std::size_t index = 0U; index < std::min(count, strong.size()); ++index) {
    total += strong[index];
  }
  return total > 0.0 ? 1 : (total < 0.0 ? -1 : 0);
}

}  // namespace

void ValidateCornerInsideBlendParameters(const CornerInsideBlendParameters & p)
{
  if (!IsFinite(p.maximum_inside_ratio) || p.maximum_inside_ratio < 0.0 ||
    p.maximum_inside_ratio > 1.0 || !IsFinite(p.curvature_threshold_m_inv) ||
    p.curvature_threshold_m_inv <= 0.0 || !IsFinite(p.transition_distance_m) ||
    p.transition_distance_m <= 0.0)
  {
    throw std::invalid_argument("invalid corner inside blend parameters");
  }
}

PlanningLane BlendCornerInsidePath(
  const PerceivedTrackGeometry & lanes, const PlanningLane & selected,
  TrackPathRole selected_role, bool avoidance_active,
  const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & planning_parameters,
  const PathConditionerParameters & path_conditioner_parameters,
  const CornerInsideBlendParameters & parameters,
  CornerInsideBlendReport & report)
{
  report = CornerInsideBlendReport{};
  if (!parameters.enable || parameters.maximum_inside_ratio <= 0.0 ||
    avoidance_active || selected_role != TrackPathRole::kTrackCenter ||
    !IsUsableReferenceLane(selected)) {return selected;}

  const auto curvature = SmoothedSignedCurvature(selected.path);
  const int turn_sign = RobustTurnSign(curvature, parameters.curvature_threshold_m_inv);
  report.turn_sign = turn_sign;
  if (turn_sign == 0) {return selected;}
  const PlanningLane & inside = turn_sign > 0 ?
    lanes.left_lane_center : lanes.right_lane_center;
  if (!IsUsableReferenceLane(inside) || inside.path.size() != selected.path.size()) {
    return selected;
  }

  std::vector<float64> arc(selected.path.size(), 0.0);
  for (std::size_t index = 1U; index < selected.path.size(); ++index) {
    arc[index] = arc[index - 1U] + std::hypot(
      selected.path[index].x - selected.path[index - 1U].x,
      selected.path[index].y - selected.path[index - 1U].y);
  }
  std::size_t first = selected.path.size();
  std::size_t last = 0U;
  for (std::size_t index = 0U; index < curvature.size(); ++index) {
    if (curvature[index] * static_cast<float64>(turn_sign) >=
      parameters.curvature_threshold_m_inv)
    {
      first = std::min(first, index);
      last = std::max(last, index);
    }
  }
  if (first >= selected.path.size()) {return selected;}

  report.requested = true;
  // 최대 안쪽 비율부터 10%씩 줄여, 물리·도로·장애물 검사를 만족하는 가장
  // 공격적인 경로만 채택한다. 따라서 ratio=1이 불가능한 좁은 코너도 기능을
  // 통째로 끄지 않고 가능한 만큼만 안쪽으로 들어간다.
  for (std::size_t attempt = 0U; attempt < 10U; ++attempt) {
    const float64 attempt_scale = 1.0 - 0.1 * static_cast<float64>(attempt);
    PlanningLane blended = selected;
    float64 peak_ratio = 0.0;
    for (std::size_t index = 0U; index < blended.path.size(); ++index) {
      const float64 entry_start = std::max(
        0.0, arc[first] - parameters.transition_distance_m);
      const float64 entry = SmoothStep(
        (arc[index] - entry_start) /
        std::max(parameters.transition_distance_m, arc[first] - entry_start));
      float64 exit = 1.0;
      if (index > last) {
        exit = 1.0 - SmoothStep(
          (arc[index] - arc[last]) / parameters.transition_distance_m);
      }
      float64 ratio = attempt_scale * parameters.maximum_inside_ratio *
        std::min(entry, exit);
      if (index == 0U) {ratio = 0.0;}
      peak_ratio = std::max(peak_ratio, ratio);
      blended.path[index].x += ratio * (inside.path[index].x - selected.path[index].x);
      blended.path[index].y += ratio * (inside.path[index].y - selected.path[index].y);
    }

    PathConditionReport condition_report;
    PlanningLane conditioned = ConditionPath(
      blended, lanes.left_track_boundary, lanes.right_track_boundary,
      planning_parameters, path_conditioner_parameters, condition_report);
    report.condition_status = condition_report.status;
    if (!condition_report.valid() ||
      !IsSweptVehiclePathClear(conditioned.path, obstacles, planning_parameters))
    {
      continue;
    }
    report.peak_blend_ratio = peak_ratio;
    report.applied = true;
    return conditioned;
  }
  return selected;
}
