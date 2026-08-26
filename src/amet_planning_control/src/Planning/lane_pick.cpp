#include "Planning/lane_pick.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "Planning/planning.hpp"

namespace
{

// 도로 중앙에서 얼마나 벗어난 경로인가. **차량 축이 아니라 중앙 기준**이다.
// 차가 도로 오른쪽에 있으면 line2 가 차축에는 더 가깝지만 도로 중앙에서는
// 반 차로만큼 벗어나 있다. 차축 기준으로 고르면 장애물이 없는데도 평시 주행이
// 차로 중심으로 밀려난다 — 실제로 그렇게 만들었더니 빈 도로에서 yellow 선택이
// 38.9% 로 떨어졌다.
float64 DeviationFromCentre(
  const std::vector<Point2D> & path, const std::vector<Point2D> & centre)
{
  if (path.empty()) return std::numeric_limits<float64>::infinity();
  if (centre.empty()) {
    float64 total = 0.0;
    for (const auto & point : path) total += std::abs(point.y);
    return total / static_cast<float64>(path.size());
  }
  float64 total = 0.0;
  for (const auto & point : path) {
    // 중앙 경로에서 같은 x 의 y 를 찾아 뺀다. 다섯이 한 곡선의 평행 이동이라
    // 이 값은 사실상 상수이고, 그것이 곧 그 경로의 차로 오프셋이다.
    float64 nearest = centre.front().y;
    float64 best = std::numeric_limits<float64>::infinity();
    for (const auto & c : centre) {
      const float64 d = std::abs(c.x - point.x);
      if (d < best) {best = d; nearest = c.y;}
    }
    total += std::abs(point.y - nearest);
  }
  return total / static_cast<float64>(path.size());
}

// Distance from a point to a segment, so a cone between two path samples is not
// missed.  Sampling only the vertices would let a 0.13 m cone slip through a
// 0.20 m gap, which is exactly the spacing the corridor publishes.
float64 PointSegmentDistance(
  const Point2D & point, const Point2D & from, const Point2D & to)
{
  const float64 dx = to.x - from.x;
  const float64 dy = to.y - from.y;
  const float64 length_squared = dx * dx + dy * dy;
  if (length_squared <= 1.0e-12) {
    return std::hypot(point.x - from.x, point.y - from.y);
  }
  float64 t = ((point.x - from.x) * dx + (point.y - from.y) * dy) / length_squared;
  t = std::clamp(t, 0.0, 1.0);
  return std::hypot(point.x - (from.x + t * dx), point.y - (from.y + t * dy));
}

}  // namespace

std::vector<Obstacle2D> KeepObstaclesOnRoad(
  const std::vector<Obstacle2D> & obstacles, const DrivableGrid & grid)
{
  if (!IsDrivableGridValid(grid)) return obstacles;
  std::vector<Obstacle2D> kept;
  kept.reserve(obstacles.size());
  for (const auto & obstacle : obstacles) {
    if (!IsFinite(obstacle.x) || !IsFinite(obstacle.y)) continue;
    if (obstacle.x < 0.0 || obstacle.x > c_LANE_PICK_HORIZON_M) continue;
    std::size_t x_index = 0U;
    std::size_t y_index = 0U;
    if (!WorldToDrivableGrid(Point2D{obstacle.x, obstacle.y}, grid, x_index, y_index)) {
      // 격자 밖은 "도로 아님"이 아니라 **모름**이다. 버리면 창을 좁힌 것이 곧
      // 회피를 끈 것이 된다 — 좁은 창에서 그 밖의 콘은 존재하지 않는 것이
      // 되어 버린다. 모르는 것은 남기고, 진짜로 멀거나 뒤에 있는 것은 위의
      // 지평 검사가 이미 걸렀다.
      kept.push_back(obstacle);
      continue;
    }
    if (grid.data[y_index * grid.width + x_index] != 0) continue;
    kept.push_back(obstacle);
  }
  return kept;
}

float64 PathObstacleClearance(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles)
{
  if (path.size() < 2U) return 0.0;
  float64 worst = std::numeric_limits<float64>::infinity();
  for (const auto & obstacle : obstacles) {
    float64 nearest = std::numeric_limits<float64>::infinity();
    for (std::size_t index = 1U; index < path.size(); ++index) {
      nearest = std::min(nearest,
        PointSegmentDistance(Point2D{obstacle.x, obstacle.y}, path[index - 1], path[index]));
    }
    worst = std::min(worst, nearest - obstacle.radius);
  }
  return worst;
}

LanePickResult PickLane(
  const PerceivedLaneGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters)
{
  LanePickResult result;
  result.obstacles_seen = obstacles.size();
  const auto on_road = KeepObstaclesOnRoad(obstacles, lanes.drivable_grid);
  result.obstacles_on_road = on_road.size();

  // 도로 중앙은 yellow 다. 없으면 white_center, 그것도 없으면 기준이 없다.
  const std::vector<Point2D> & centre_path =
    IsUsableReferenceLane(lanes.yellow) ? lanes.yellow.path
    : (IsUsableReferenceLane(lanes.white_center) ? lanes.white_center.path
                                                 : std::vector<Point2D>{});

  const std::pair<LaneSource, const PlanningLane *> order[] = {
    {LaneSource::kYellow, &lanes.yellow},
    {LaneSource::kWhiteCenter, &lanes.white_center},
    {LaneSource::kWhiteLine1, &lanes.white_line1},
    {LaneSource::kWhiteLine2, &lanes.white_line2},
    {LaneSource::kWhiteLeft, &lanes.white_left},
    {LaneSource::kWhiteRight, &lanes.white_right},
  };

  for (const auto & [source, lane] : order) {
    if (!IsUsableReferenceLane(*lane)) continue;
    LanePickCandidate candidate;
    candidate.source = source;
    candidate.lane = lane;
    candidate.mean_abs_offset_m = DeviationFromCentre(lane->path, centre_path);
    candidate.obstacle_clearance_m = PathObstacleClearance(lane->path, on_road);
    candidate.clear = candidate.obstacle_clearance_m >= c_LANE_PICK_CLEARANCE_M;
    candidate.clear_with_margin = candidate.obstacle_clearance_m >=
      c_LANE_PICK_CLEARANCE_M + std::max(parameters.avoid_margin_m, 0.0);
    result.candidates.push_back(candidate);
  }
  if (result.candidates.empty()) return result;

  // Prefer a lane that clears every obstacle; among those, the one that keeps
  // the car nearest the middle of the road.  Falling back to "least bad" rather
  // than stopping is deliberate: a stop on a track with nowhere to go is worse
  // than brushing past, and the controller still has its own limits.
  //
  // 여유를 둔 선(clear_with_margin)을 먼저 본다: 마진 없이 최소 여유만 보면
  // 문턱을 간신히 넘는 중앙선이 "통과"로 판정돼 옆 선으로 옮길 이유가 없어져
  // 콘을 스칠 수 있다(avoid_margin_m 0 이면 clear 와 동일해 이전 동작 그대로).
  const auto pick_nearest = [&](bool (*accept)(const LanePickCandidate &)) {
      const LanePickCandidate * chosen = nullptr;
      for (const auto & candidate : result.candidates) {
        if (!accept(candidate)) continue;
        if (chosen == nullptr || candidate.mean_abs_offset_m < chosen->mean_abs_offset_m) {
          chosen = &candidate;
        }
      }
      return chosen;
    };
  const LanePickCandidate * best =
    pick_nearest([](const LanePickCandidate & c) {return c.clear_with_margin;});
  if (best == nullptr) {
    best = pick_nearest([](const LanePickCandidate & c) {return c.clear;});
  }
  if (best == nullptr) {
    for (const auto & candidate : result.candidates) {
      if (best == nullptr ||
        candidate.obstacle_clearance_m > best->obstacle_clearance_m)
      {
        best = &candidate;
      }
    }
  }
  result.valid = true;
  result.source = best->source;
  result.lane = *best->lane;
  result.lane.drivable_grid = lanes.drivable_grid;
  if (best->source != LaneSource::kYellow) {
    result.lane.confidence = 1.0;
    result.lane.has_corner = false;
    result.lane.distance_to_corner_m = 0.0;
  }
  return result;
}
