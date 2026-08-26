#include "Planning/corridor_guard.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "Planning/planning.hpp"

namespace
{

void CarryLane(PlanningLane & lane, float64 speed, float64 yaw_rate, float64 dt)
{
  for (auto & point : lane.path) point = CarryPoint(point, speed, yaw_rate, dt);
  lane.heading_rad -= yaw_rate * dt;
}

void CarryGeometry(PerceivedLaneGeometry & lanes, float64 speed, float64 yaw_rate, float64 dt)
{
  for (auto * lane : {&lanes.yellow, &lanes.white_center, &lanes.white_line1,
      &lanes.white_line2, &lanes.white_left, &lanes.white_right})
  {
    if (lane->valid) CarryLane(*lane, speed, yaw_rate, dt);
  }
}

}  // namespace

float64 ImpliedCurvature(const std::vector<Point2D> & path) noexcept
{
  if (path.size() < 3U) return 0.0;
  const float64 dx = path.back().x - path.front().x;
  const float64 dy = path.back().y - path.front().y;
  const float64 chord = std::hypot(dx, dy);
  if (chord < 0.2) return 0.0;      // 너무 짧으면 방위각 자체가 의미 없다
  float64 length = 0.0;
  for (std::size_t index = 1U; index < path.size(); ++index) {
    length += std::hypot(path[index].x - path[index - 1U].x,
      path[index].y - path[index - 1U].y);
  }
  if (length < 0.2) return 0.0;
  return std::abs(2.0 * std::atan2(dy, dx)) / length;
}

Point2D CarryPoint(
  const Point2D & point, float64 speed_mps, float64 yaw_rate_rps, float64 dt_sec) noexcept
{
  // 자차가 앞으로 v*dt 가고 yaw_rate*dt 만큼 돌았다. 옛 좌표의 점을 새 좌표로
  // 옮기려면 그만큼 뒤로 밀고 반대로 돌린다.
  const float64 forward = speed_mps * dt_sec;
  const float64 turn = -yaw_rate_rps * dt_sec;
  const float64 shifted_x = point.x - forward;
  const float64 shifted_y = point.y;
  const float64 cosine = std::cos(turn);
  const float64 sine = std::sin(turn);
  return Point2D{shifted_x * cosine - shifted_y * sine,
    shifted_x * sine + shifted_y * cosine};
}

float64 RoadHalfWidth(const PerceivedLaneGeometry & lanes) noexcept
{
  if (!IsUsableReferenceLane(lanes.white_left) ||
    !IsUsableReferenceLane(lanes.white_right))
  {
    return 0.0;
  }
  // 같은 x 에서의 좌우 간격을 여러 점에서 재고 중앙값을 쓴다. 한 점만 보면
  // 경계가 한 군데 튀는 것에 폭이 끌려간다.
  std::vector<float64> widths;
  widths.reserve(lanes.white_left.path.size());
  for (const auto & left : lanes.white_left.path) {
    float64 best = std::numeric_limits<float64>::infinity();
    float64 nearest_y = 0.0;
    for (const auto & right : lanes.white_right.path) {
      const float64 gap = std::abs(right.x - left.x);
      if (gap < best) {best = gap; nearest_y = right.y;}
    }
    if (best < 0.10) widths.push_back(std::abs(left.y - nearest_y));
  }
  if (widths.empty()) return 0.0;
  const std::size_t middle = widths.size() / 2U;
  std::nth_element(widths.begin(), widths.begin() + middle, widths.end());
  return 0.5 * widths[middle];
}

void CorridorGuard::Reset() noexcept
{
  remembered_ = PerceivedLaneGeometry{};
  has_memory_ = false;
  memory_age_sec_ = 0.0;
}

CorridorGuardReport CorridorGuard::Apply(
  PerceivedLaneGeometry & lanes, float64 speed_mps, float64 yaw_rate_rps,
  float64 dt_sec, const CorridorGuardParameters & parameters)
{
  CorridorGuardReport report;
  const float64 step = std::clamp(dt_sec, 0.0, 0.5);

  // 기억을 나이 먹인다. B 가 켜져 있을 때만 움직임을 보정한다 — 꺼져 있으면
  // 한 프레임짜리 홀드라 보정할 거리가 없다.
  if (has_memory_) {
    memory_age_sec_ += step;
    if (parameters.memory_sec > 0.0) {
      CarryGeometry(remembered_, speed_mps, yaw_rate_rps, step);
    }
    const float64 retention = std::max(parameters.memory_sec, step);
    if (memory_age_sec_ > retention) {
      has_memory_ = false;
      remembered_ = PerceivedLaneGeometry{};
    }
  }

  const std::vector<Point2D> & reference =
    IsUsableReferenceLane(lanes.yellow) ? lanes.yellow.path
    : (IsUsableReferenceLane(lanes.white_center) ? lanes.white_center.path
                                                 : std::vector<Point2D>{});
  const bool usable = !reference.empty();
  report.curvature = usable ? ImpliedCurvature(reference) : 0.0;
  report.infeasible = usable && parameters.max_curvature > 0.0 &&
    report.curvature > parameters.max_curvature;

  if (usable && !report.infeasible) {
    // 쓸 만한 관측이다. 기억을 갈아 끼운다.
    remembered_ = lanes;
    has_memory_ = true;
    memory_age_sec_ = 0.0;
    report.memory_age_sec = 0.0;
    return report;
  }

  // 버렸거나 애초에 없다. 기억이 있으면 그걸 쓴다. 없으면 그대로 내보낸다 —
  // 여기서 무효로 만들면 제어가 멈추는데, 멈추는 것보다 마지막으로 믿을 만한
  // 코리도를 잠깐 더 쓰는 편이 낫다.
  if (has_memory_) {
    const DrivableGrid grid = lanes.drivable_grid;   // 격자는 늘 이번 프레임 것
    lanes = remembered_;
    lanes.drivable_grid = grid;
    report.filled_from_memory = true;
  }
  report.memory_age_sec = memory_age_sec_;
  return report;
}
