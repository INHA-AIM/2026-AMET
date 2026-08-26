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
    if (grid.data[y_index * grid.width + x_index] != 0) {
      // 가까운 곳에서 "도로 아님"은 믿는다. 먼 곳에서는 못 믿는다 — BEV 에서
      // 10 cm 가 1.5 m 밖이면 1.6 픽셀, 2.0 m 밖이면 0.9 픽셀이라 도로 경계가
      // 한 픽셀 흔들리는 것만으로 콘이 도로 밖으로 판정된다. 지평을 1.80 m 로
      // 늘린 것은 미리 반응하기 위한 것인데, 거기서 마스크를 그대로 믿으면
      // 늘린 만큼이 그대로 버려진다.
      if (obstacle.x <= c_LANE_PICK_MASK_TRUST_M) continue;
    }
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

int LaneStep(LaneSource source) noexcept
{
  switch (source) {
    case LaneSource::kWhiteRight: return -2;
    case LaneSource::kWhiteLine2: return -1;
    case LaneSource::kWhiteLine1: return +1;
    case LaneSource::kWhiteLeft: return +2;
    default: return 0;               // yellow, white_center, none = 도로 중앙
  }
}

float64 LaneHoldSeconds(float64 speed_mps, float64 scale) noexcept
{
  if (scale <= 0.0) return 0.0;
  if (!IsFinite(speed_mps) || speed_mps <= 0.05) return c_LANE_PICK_HOLD_MAX_SEC * scale;
  return scale * std::clamp(c_LANE_PICK_STEP_TRAVEL_M / speed_mps,
    c_LANE_PICK_HOLD_MIN_SEC, c_LANE_PICK_HOLD_MAX_SEC);
}

float64 CorridorTurnDegrees(const std::vector<Point2D> & path) noexcept
{
  // 첫 점에서 끝 점으로 그은 현(chord)의 방위각. 국소 heading 차를 쓰지 않는
  // 것은 그것이 잡음이기 때문이다 — 위 헤더의 실측을 볼 것.
  if (path.size() < 4U) return 0.0;
  const float64 dx = path.back().x - path.front().x;
  const float64 dy = path.back().y - path.front().y;
  if (std::hypot(dx, dy) < 0.2) return 0.0;
  return std::atan2(dy, dx) * 180.0 / c_PI;
}

float64 CorridorCornerDistance(
  const std::vector<Point2D> & path, float64 threshold_deg) noexcept
{
  if (path.size() < 4U || !IsFinite(threshold_deg) || threshold_deg <= 0.0) return -1.0;
  float64 arc_length = 0.0;
  for (std::size_t index = 1U; index < path.size(); ++index) {
    arc_length += std::hypot(
      path[index].x - path[index - 1U].x, path[index].y - path[index - 1U].y);
    const float64 dx = path[index].x - path.front().x;
    const float64 dy = path[index].y - path.front().y;
    // 짧은 현의 방위각은 잡음이다. CorridorTurnDegrees 와 같은 문턱을 쓴다.
    if (std::hypot(dx, dy) < 0.2) continue;
    if (std::abs(std::atan2(dy, dx)) * 180.0 / c_PI >= threshold_deg) return arc_length;
  }
  return -1.0;
}

int CornerTargetStep(float64 turn_deg, float64 threshold_deg) noexcept
{
  // 코너 안쪽을 노린다. 바깥으로 밀리고 나서 되돌리는 것보다, 처음부터 안쪽에
  // 붙는 편이 최소 회전반경 0.4945 m 인 차에게 훨씬 싸다 — 도로 반폭이 0.36 m
  // 이므로 안쪽 한 칸(0.18 m)만 옮겨도 필요 곡률이 눈에 띄게 떨어진다.
  // 연속 코너에서 바깥으로 밀리지 않는 것도 같은 이유다.
  if (threshold_deg <= 0.0 || !IsFinite(turn_deg)) return 0;
  const float64 magnitude = std::abs(turn_deg);
  if (magnitude < threshold_deg) return 0;
  const int inside = turn_deg > 0.0 ? +1 : -1;   // 왼쪽으로 굽으면 안쪽이 왼쪽
  return magnitude >= 2.0 * threshold_deg ? 2 * inside : inside;
}

LanePickResult PickLane(
  const PerceivedLaneGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters, LanePickMemory * memory,
  float64 dt_sec, float64 speed_mps)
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

  result.corner_deg = CorridorTurnDegrees(centre_path);
  result.corner_distance_m =
    CorridorCornerDistance(centre_path, parameters.corner_inside_deg);
  result.target_step = CornerTargetStep(result.corner_deg, parameters.corner_inside_deg);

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
    candidate.step = LaneStep(source);
    candidate.mean_abs_offset_m = DeviationFromCentre(lane->path, centre_path);
    candidate.obstacle_clearance_m = PathObstacleClearance(lane->path, on_road);
    candidate.clear = candidate.obstacle_clearance_m >= c_LANE_PICK_CLEARANCE_M;
    candidate.clear_with_margin = candidate.obstacle_clearance_m >=
      c_LANE_PICK_CLEARANCE_M + std::max(parameters.avoid_margin_m, 0.0);
    result.candidates.push_back(candidate);
  }
  if (result.candidates.empty()) return result;

  // 목표 칸에서 가장 가까운 것을 고른다. 장애물이 없으면 목표는 0(도로 중앙)
  // 이거나 코너 안쪽이고, 있으면 그 중 확실히 비켜가는 것부터 본다.
  const auto pick_nearest_to_target = [&](bool (*accept)(const LanePickCandidate &)) {
      const LanePickCandidate * best = nullptr;
      float64 best_cost = 0.0;
      for (const auto & candidate : result.candidates) {
        if (!accept(candidate)) continue;
        // 같은 칸이 둘(yellow/white_center)일 때는 중앙에서 덜 벗어난 쪽.
        const float64 cost = std::abs(candidate.step - result.target_step) +
          0.001 * candidate.mean_abs_offset_m;
        if (best == nullptr || cost < best_cost) {best = &candidate; best_cost = cost;}
      }
      return best;
    };

  // 세 단계로 물러선다. 확실히 비켜가는 선 -> 겨우 비켜가는 선 -> 가장 덜 나쁜
  // 선. 실차에서 첫 콘을 스친 것은 두 번째 단계가 첫 번째보다 먼저 걸렸기
  // 때문이다: 여유가 문턱을 간신히 넘는 중앙선이 "통과"로 판정돼 옆 선으로
  // 옮길 이유가 없어졌다. 마진을 둔 단계를 앞에 놓으면 line1/line2 를 고른다.
  const LanePickCandidate * best =
    pick_nearest_to_target([](const LanePickCandidate & c) {return c.clear_with_margin;});
  if (best == nullptr) {
    best = pick_nearest_to_target([](const LanePickCandidate & c) {return c.clear;});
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
  result.desired = best->source;

  // 한 칸씩 경유한다. 목적지가 두 칸 떨어져 있으면 옆 칸을 먼저 거치고, 거기서
  // 속도에 맞는 시간만큼 머문 다음에 계속 간다. 직진 중에는 중앙 칸의 점유
  // 시간이 이미 한참 쌓여 있으므로 회피 시작은 즉시 일어난다 — 점유 조건이
  // 무는 것은 방금 도착한 경유 칸뿐이다.
  if (memory != nullptr) {
    const int held_step = LaneStep(memory->held);
    const bool held_usable = std::any_of(result.candidates.begin(), result.candidates.end(),
      [&](const LanePickCandidate & c) {return c.source == memory->held;});
    if (memory->held == LaneSource::kNone || !held_usable) {
      memory->held = best->source;
      memory->held_for_sec = 0.0;
    } else if (best->step != held_step) {
      const LanePickCandidate * current = nullptr;
      for (const auto & candidate : result.candidates) {
        if (candidate.source == memory->held) current = &candidate;
      }
      // 지금 칸이 위험하면 점유 시간을 기다리지 않는다. 안전이 조향감을 이긴다.
      const bool must_leave = current != nullptr && !current->clear;
      if (!must_leave &&
        memory->held_for_sec < LaneHoldSeconds(speed_mps, parameters.lane_hold_scale))
      {
        result.holding = true;
        best = current;
      } else {
        const int step_towards = best->step > held_step ? +1 : -1;
        const int next_step = held_step + step_towards;
        const LanePickCandidate * via = nullptr;
        for (const auto & candidate : result.candidates) {
          if (candidate.step == next_step &&
            (via == nullptr || candidate.mean_abs_offset_m < via->mean_abs_offset_m))
          {
            via = &candidate;
          }
        }
        if (via != nullptr) best = via;
        memory->held = best->source;
        memory->held_for_sec = 0.0;
      }
    }
    if (!result.holding && memory->held == best->source) {
      memory->held_for_sec += std::max(dt_sec, 0.0);
    }
    memory->held = best->source;
  }

  result.valid = true;
  result.source = best->source;
  result.lane = *best->lane;
  result.lane.drivable_grid = lanes.drivable_grid;
  if (best->source != LaneSource::kYellow) {
    // 흰 선은 코리도의 평행 이동이라 신뢰도라는 개념이 없다.
    result.lane.confidence = 1.0;
  }

  // 코너는 코리도 기하에서 낸다. 예전에는 흰 선을 고르면 has_corner 를 지웠고,
  // 인지도 그 값을 채우지 않아(항상 false) 코너 감속과 코너 lookahead 가 한
  // 번도 걸리지 않았다. 이제 어느 칸을 고르든 같은 판정을 준다.
  if (result.corner_distance_m >= 0.0) {
    result.lane.has_corner = true;
    result.lane.distance_to_corner_m = result.corner_distance_m;
  } else if (best->source != LaneSource::kYellow) {
    // 흰 선에는 인지가 실어 보낸 코너 정보가 없다. 남은 값을 끌고 가지 않는다.
    result.lane.has_corner = false;
    result.lane.distance_to_corner_m = 0.0;
  }
  // yellow 는 구 HSV 파이프라인이 코너를 실어 보낼 수 있으므로 그대로 둔다.
  return result;
}
