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
float64 MeanOffsetFromCentre(
  const std::vector<Point2D> & path, const std::vector<Point2D> & centre)
{
  if (path.empty()) {return std::numeric_limits<float64>::infinity();}
  if (centre.empty()) {
    float64 total = 0.0;
    for (const auto & point : path) {
      total += point.y;
    }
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
    total += point.y - nearest;
  }
  return total / static_cast<float64>(path.size());
}

// Distance from a point to a segment, so a cone between two path samples is not
// missed.  Sampling only the vertices would let a 0.14 m cone slip through a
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

enum class RoadSupport
{
  kUnknown,
  kInside,
  kOutside
};

// Corridor의 좌·우 경계는 같은 centre curve의 같은 호 길이 위치에서 만들어진다.
// 따라서 두 인접 centre 단면 사이에 장애물을 투영한 뒤, 같은 비율의 좌·우
// 단면과 장애물 원이 겹치는지 보면 직선뿐 아니라 세로에 가까운 코너도 x 좌표
// 하나로 비교하지 않고 판정할 수 있다.
RoadSupport BoundaryRoadSupport(
  const Obstacle2D & obstacle, const PerceivedTrackGeometry & lanes)
{
  const auto & left = lanes.left_track_boundary;
  const auto & right = lanes.right_track_boundary;
  if (!IsUsableReferenceLane(left) || !IsUsableReferenceLane(right) ||
    left.path.size() != right.path.size() || left.path.size() < 2U)
  {
    return RoadSupport::kUnknown;
  }

  bool has_longitudinal_projection = false;
  float64 nearest_centre_squared = std::numeric_limits<float64>::infinity();
  Point2D nearest_left;
  Point2D nearest_right;
  for (std::size_t index = 0U; index + 1U < left.path.size(); ++index) {
    const Point2D centre_from{
      0.5 * (left.path[index].x + right.path[index].x),
      0.5 * (left.path[index].y + right.path[index].y)};
    const Point2D centre_to{
      0.5 * (left.path[index + 1U].x + right.path[index + 1U].x),
      0.5 * (left.path[index + 1U].y + right.path[index + 1U].y)};
    const float64 dx = centre_to.x - centre_from.x;
    const float64 dy = centre_to.y - centre_from.y;
    const float64 length_squared = dx * dx + dy * dy;
    if (length_squared <= 1.0e-12) {continue;}
    const float64 ratio =
      ((obstacle.x - centre_from.x) * dx + (obstacle.y - centre_from.y) * dy) /
      length_squared;
    // 첫/마지막 단면 밖은 카메라 경계가 아니라 단지 관측 지평의 끝일 수 있다.
    // 여기서 outside로 단정하지 않고 아래 grid 보조 판정으로 넘긴다.
    if (ratio < 0.0 || ratio > 1.0) {continue;}
    const Point2D projected{
      centre_from.x + ratio * dx,
      centre_from.y + ratio * dy};
    const float64 centre_squared =
      (obstacle.x - projected.x) * (obstacle.x - projected.x) +
      (obstacle.y - projected.y) * (obstacle.y - projected.y);
    if (centre_squared >= nearest_centre_squared) {continue;}
    nearest_centre_squared = centre_squared;
    has_longitudinal_projection = true;
    nearest_left = {
      left.path[index].x + ratio * (left.path[index + 1U].x - left.path[index].x),
      left.path[index].y + ratio * (left.path[index + 1U].y - left.path[index].y)};
    nearest_right = {
      right.path[index].x + ratio * (right.path[index + 1U].x - right.path[index].x),
      right.path[index].y + ratio * (right.path[index + 1U].y - right.path[index].y)};
  }
  if (!has_longitudinal_projection) {return RoadSupport::kUnknown;}

  // 중심이 약간 경계 밖이어도 obstacle 안전 원이 도로와 겹치면 보수적으로
  // 남긴다. 이후 swept rectangle 충돌 검사가 실제 주행 경로와의 여유를 판단한다.
  const float64 overlap_distance = std::max(0.0, obstacle.radius) + 1.0e-6;
  return PointSegmentDistance(
    Point2D{obstacle.x, obstacle.y}, nearest_right, nearest_left) <= overlap_distance ?
    RoadSupport::kInside : RoadSupport::kOutside;
}

bool GridMaySupportObstacle(const Obstacle2D & obstacle, const DrivableGrid & grid)
{
  if (!IsDrivableGridValid(grid)) {return true;}
  std::size_t centre_x = 0U;
  std::size_t centre_y = 0U;
  if (!WorldToDrivableGrid(
      Point2D{obstacle.x, obstacle.y}, grid, centre_x, centre_y))
  {
    return true;  // 격자 밖은 non-drivable이 아니라 camera-unknown이다.
  }
  if (grid.data[centre_y * grid.width + centre_x] <= 0) {return true;}

  // 콘 중심 한 셀은 모델이 의도대로 검게 만들 수 있다. 안전 원 안의 어느 한
  // 셀이라도 road 또는 unknown이면 road와 겹칠 가능성이 있으므로 남긴다.
  const float64 radius = std::max(std::max(0.0, obstacle.radius), grid.resolution_m);
  const long long cells = static_cast<long long>(std::ceil(radius / grid.resolution_m));
  const long long x0 = static_cast<long long>(centre_x);
  const long long y0 = static_cast<long long>(centre_y);
  for (long long dy = -cells; dy <= cells; ++dy) {
    const long long yi = y0 + dy;
    if (yi < 0 || yi >= static_cast<long long>(grid.height)) {continue;}
    for (long long dx = -cells; dx <= cells; ++dx) {
      const long long xi = x0 + dx;
      if (xi < 0 || xi >= static_cast<long long>(grid.width)) {continue;}
      const float64 cell_dx = static_cast<float64>(dx) * grid.resolution_m;
      const float64 cell_dy = static_cast<float64>(dy) * grid.resolution_m;
      if (cell_dx * cell_dx + cell_dy * cell_dy > radius * radius) {continue;}
      if (grid.data[static_cast<std::size_t>(yi) * grid.width +
        static_cast<std::size_t>(xi)] <= 0)
      {
        return true;
      }
    }
  }
  return false;
}

PlanningLane MakeEmergencyLimit(
  const PlanningLane & boundary, const PlanningLane & opposite_boundary,
  float64 inset_m, bool is_left)
{
  PlanningLane limit;
  if (!IsUsableReferenceLane(boundary) || !IsUsableReferenceLane(opposite_boundary) ||
    boundary.path.size() != opposite_boundary.path.size())
  {
    return limit;
  }

  limit = boundary;
  limit.path.clear();
  limit.path.reserve(boundary.path.size());
  for (std::size_t index = 0U; index < boundary.path.size(); ++index) {
    const auto & edge = boundary.path[index];
    const auto & other = opposite_boundary.path[index];
    const float64 across_x = is_left ? edge.x - other.x : other.x - edge.x;
    const float64 across_y = is_left ? edge.y - other.y : other.y - edge.y;
    const float64 width = std::hypot(across_x, across_y);
    if (width <= inset_m + 1.0e-6) {return PlanningLane{};}
    // across는 항상 도로 바깥쪽을 향한다. 경계에서 그 반대 방향으로 차량
    // 반폭+road margin만큼 들어온 위치가 차량 중심의 비상 한계다.
    limit.path.push_back({
      edge.x - inset_m * across_x / width,
      edge.y - inset_m * across_y / width});
  }
  if (limit.path.size() >= 2U) {
    const auto & first = limit.path.front();
    const auto & last = limit.path.back();
    limit.heading_rad = std::atan2(last.y - first.y, last.x - first.x);
  }
  return limit;
}

}  // namespace

float64 RequiredPathClearance(const PlanningParameters & parameters)
{
  return parameters.vehicle_half_width_m + parameters.obstacle_clearance_margin_m;
}

std::vector<Obstacle2D> KeepObstaclesOnRoad(
  const std::vector<Obstacle2D> & obstacles, const PerceivedTrackGeometry & lanes)
{
  std::vector<Obstacle2D> kept;
  kept.reserve(obstacles.size());
  for (const auto & obstacle : obstacles) {
    if (!IsFinite(obstacle.x) || !IsFinite(obstacle.y)) {continue;}
    if (obstacle.x < c_LANE_PICK_REAR_HORIZON_M ||
      obstacle.x > c_LANE_PICK_HORIZON_M) {continue;}
    const RoadSupport boundary_support = BoundaryRoadSupport(obstacle, lanes);
    if (boundary_support == RoadSupport::kInside) {
      kept.push_back(obstacle);
      continue;
    }
    if (boundary_support == RoadSupport::kOutside) {continue;}
    if (GridMaySupportObstacle(obstacle, lanes.drivable_grid)) {kept.push_back(obstacle);}
  }
  return kept;
}

float64 PathObstacleClearance(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles)
{
  if (path.size() < 2U) {return 0.0;}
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

TrackPathPickResult PickTrackPath(
  const PerceivedTrackGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters)
{
  TrackPathPickResult result;
  result.obstacles_seen = obstacles.size();
  const auto on_road = KeepObstaclesOnRoad(obstacles, lanes);
  result.obstacles_on_road = on_road.size();

  const std::vector<Point2D> & centre_path = lanes.track_center.path;
  const float64 emergency_inset_m =
    parameters.vehicle_half_width_m + parameters.road_edge_margin_m;
  const PlanningLane left_emergency = MakeEmergencyLimit(
    lanes.left_track_boundary, lanes.right_track_boundary, emergency_inset_m, true);
  const PlanningLane right_emergency = MakeEmergencyLimit(
    lanes.right_track_boundary, lanes.left_track_boundary, emergency_inset_m, false);

  // 정상 주행 후보는 세 중심 경로뿐이다. 비상 한계는 세 경로 모두 장애물에
  // 막혔을 때만 선택될 수 있도록 동일 오프셋이면 뒤에 놓는다.
  const std::pair<TrackPathRole, const PlanningLane *> order[] = {
    {TrackPathRole::kTrackCenter, &lanes.track_center},
    {TrackPathRole::kLeftLaneCenter, &lanes.left_lane_center},
    {TrackPathRole::kRightLaneCenter, &lanes.right_lane_center},
    {TrackPathRole::kLeftEmergencyLimit, &left_emergency},
    {TrackPathRole::kRightEmergencyLimit, &right_emergency},
  };

  for (const auto & [role, lane] : order) {
    if (!IsUsableReferenceLane(*lane)) {continue;}
    TrackPathCandidate candidate;
    candidate.role = role;
    candidate.lane = *lane;
    candidate.mean_offset_m = MeanOffsetFromCentre(lane->path, centre_path);
    candidate.mean_abs_offset_m = std::abs(candidate.mean_offset_m);
    candidate.obstacle_clearance_m = PathObstacleClearance(lane->path, on_road);
    candidate.inside_road_envelope = IsTrackPathInsideEnvelope(
      *lane, lanes.left_track_boundary, lanes.right_track_boundary, parameters);
    candidate.clear = candidate.inside_road_envelope &&
      candidate.obstacle_clearance_m >= RequiredPathClearance(parameters);
    result.candidates.push_back(candidate);
  }
  if (result.candidates.empty()) {return result;}

  // Prefer a lane that clears every obstacle; among those, the one that keeps
  // the car nearest the middle of the road.  Falling back to "least bad" rather
  // than stopping is deliberate: a stop on a track with nowhere to go is worse
  // than brushing past, and the controller still has its own limits.
  const TrackPathCandidate * best = nullptr;
  for (const auto & candidate : result.candidates) {
    if (!candidate.clear) {continue;}
    if (best == nullptr || candidate.mean_abs_offset_m < best->mean_abs_offset_m) {
      best = &candidate;
    }
  }
  if (best == nullptr) {
    for (const auto & candidate : result.candidates) {
      if (best == nullptr ||
        (candidate.inside_road_envelope && !best->inside_road_envelope) ||
        (candidate.inside_road_envelope == best->inside_road_envelope &&
        candidate.obstacle_clearance_m > best->obstacle_clearance_m))
      {
        best = &candidate;
      }
    }
  }
  result.valid = true;
  result.role = best->role;
  result.lane = best->lane;
  result.lane.drivable_grid = lanes.drivable_grid;
  if (best->role != TrackPathRole::kTrackCenter) {
    result.lane.confidence = 1.0;
    result.lane.has_corner = false;
    result.lane.distance_to_corner_m = 0.0;
  }
  return result;
}
