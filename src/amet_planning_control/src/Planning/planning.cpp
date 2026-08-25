#include "Planning/planning.hpp"
#include "CollisionCheck/collision_check.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

using namespace std;

namespace
{
constexpr float64 kBoundaryClearanceM = 0.08;

struct PathPose
{
  Point2D position;
  float64 tangent_x{1.0};
  float64 tangent_y{0.0};
};

void RequirePositive(float64 value, const char * name)
{
  if (!IsFinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be finite and positive");
  }
}

float64 SmoothStep(float64 ratio)
{
  const float64 t = ClampValue(ratio, 0.0, 1.0);
  return t * t * t * (10.0 + t * (-15.0 + 6.0 * t));
}

bool PathPoseAtDistance(
  const std::vector<Point2D> & path, float64 distance_m, PathPose & pose)
{
  if (path.size() < 2U || !IsFinite(distance_m) || distance_m < 0.0) return false;
  float64 traversed = 0.0;
  for (std::size_t index = 0; index + 1U < path.size(); ++index) {
    const float64 dx = path[index + 1U].x - path[index].x;
    const float64 dy = path[index + 1U].y - path[index].y;
    const float64 length = Normalize2D(dx, dy);
    if (length <= std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED)) continue;
    if (distance_m <= traversed + length || index + 2U == path.size()) {
      const float64 ratio = ClampValue((distance_m - traversed) / length, 0.0, 1.0);
      pose.position = Point2D{
        path[index].x + ratio * dx,
        path[index].y + ratio * dy};
      pose.tangent_x = dx / length;
      pose.tangent_y = dy / length;
      return true;
    }
    traversed += length;
  }
  return false;
}

Point2D OffsetPosePosition(const PathPose & pose, float64 lateral_offset_m)
{
  return Point2D{
    pose.position.x - pose.tangent_y * lateral_offset_m,
    pose.position.y + pose.tangent_x * lateral_offset_m};
}

Point2D QuinticHermitePoint(
  const Point2D & end, float64 end_tangent_x, float64 end_tangent_y,
  float64 tangent_scale, float64 ratio)
{
  const float64 t = ClampValue(ratio, 0.0, 1.0);
  const float64 t2 = t * t;
  const float64 t3 = t2 * t;
  const float64 t4 = t3 * t;
  const float64 t5 = t4 * t;
  const float64 h10 = t - 6.0 * t3 + 8.0 * t4 - 3.0 * t5;
  const float64 h01 = 10.0 * t3 - 15.0 * t4 + 6.0 * t5;
  const float64 h11 = -4.0 * t3 + 7.0 * t4 - 3.0 * t5;
  return Point2D{
    h10 * tangent_scale + h01 * end.x + h11 * tangent_scale * end_tangent_x,
    h01 * end.y + h11 * tangent_scale * end_tangent_y};
}

std::vector<Point2D> TrimPathToLength(
  const std::vector<Point2D> & path, float64 maximum_length_m)
{
  if (path.empty() || !IsFinite(maximum_length_m) || maximum_length_m <= 0.0) return {};
  std::vector<Point2D> trimmed{path.front()};
  float64 traversed = 0.0;
  for (std::size_t index = 0; index + 1U < path.size(); ++index) {
    const float64 dx = path[index + 1U].x - path[index].x;
    const float64 dy = path[index + 1U].y - path[index].y;
    const float64 length = Normalize2D(dx, dy);
    if (length <= std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED)) continue;
    if (traversed + length >= maximum_length_m) {
      const float64 ratio = (maximum_length_m - traversed) / length;
      trimmed.push_back(Point2D{
        path[index].x + ratio * dx,
        path[index].y + ratio * dy});
      break;
    }
    trimmed.push_back(path[index + 1U]);
    traversed += length;
  }
  return trimmed;
}

bool PathYAtX(const std::vector<Point2D> & path, float64 x, float64 & y)
{
  for (std::size_t index = 0; index + 1U < path.size(); ++index) {
    const auto & first = path[index];
    const auto & second = path[index + 1U];
    const float64 minimum_x = std::min(first.x, second.x);
    const float64 maximum_x = std::max(first.x, second.x);
    if (x < minimum_x || x > maximum_x || maximum_x - minimum_x <= 1.0e-8) continue;
    const float64 ratio = (x - first.x) / (second.x - first.x);
    y = first.y + ratio * (second.y - first.y);
    return IsFinite(y);
  }
  return false;
}

float64 MeanAbsoluteLateralOffset(const std::vector<Point2D> & path)
{
  if (path.empty()) return std::numeric_limits<float64>::infinity();
  float64 total = 0.0;
  for (const auto & point : path) total += std::abs(point.y);
  return total / static_cast<float64>(path.size());
}

// Chaikin corner cutting을 반복해 입력 polyline의 급격한 방향 변화를 완화한다.
// 첫점과 끝점은 유지해 차량 앞의 경로 시작점과 planning horizon이 움직이지 않게 한다.
std::vector<Point2D> ChaikinSmooth(const std::vector<Point2D> & path, std::size_t iterations)
{
  if (path.size() < 3U) return path;
  std::vector<Point2D> smoothed = path;
  for (std::size_t iteration = 0; iteration < iterations; ++iteration) {
    std::vector<Point2D> next;
    next.reserve(smoothed.size() * 2U);
    next.push_back(smoothed.front());
    for (std::size_t index = 0; index + 1U < smoothed.size(); ++index) {
      const auto & first = smoothed[index];
      const auto & second = smoothed[index + 1U];
      next.push_back(Point2D{
        0.75 * first.x + 0.25 * second.x,
        0.75 * first.y + 0.25 * second.y});
      next.push_back(Point2D{
        0.25 * first.x + 0.75 * second.x,
        0.25 * first.y + 0.75 * second.y});
    }
    next.push_back(smoothed.back());
    smoothed = std::move(next);
  }
  return smoothed;
}
}  // namespace

// YAML 후보 경로 설정의 홀수 개수·양수 거리·비음수 비용을 시작 전에 검사한다.
// ==================== 플래닝 파라미터 검증 ====================
void ValidatePlanningParameters(const PlanningParameters & parameters)
{
  if (parameters.candidate_path_count < 1U || parameters.candidate_path_count % 2U == 0U) {
    throw std::invalid_argument("candidate_path_count must be a positive odd number");
  }
  RequirePositive(parameters.lateral_sample_spacing_m, "lateral_sample_spacing_m");
  RequirePositive(parameters.planning_horizon_m, "planning_horizon_m");
  RequirePositive(parameters.path_sample_spacing_m, "path_sample_spacing_m");
  if (!IsFinite(parameters.boundary_overrun_m) || parameters.boundary_overrun_m < 0.0 ||
    !IsFinite(parameters.avoidance_direction_weight) || parameters.avoidance_direction_weight < 0.0 ||
    !IsFinite(parameters.obstacle_path_influence_m) || parameters.obstacle_path_influence_m < 0.0 ||
    !IsFinite(parameters.obstacle_preparation_distance_m) || parameters.obstacle_preparation_distance_m < 0.0 ||
    !IsFinite(parameters.minimum_lateral_shift_length_m) || parameters.minimum_lateral_shift_length_m <= 0.0 ||
    parameters.minimum_lateral_shift_length_m > parameters.planning_horizon_m ||
    !IsFinite(parameters.long_preview_horizon_m) ||
    parameters.long_preview_horizon_m < parameters.planning_horizon_m ||
    !IsFinite(parameters.preview_cost_spread_decay) ||
    parameters.preview_cost_spread_decay < 0.0 || parameters.preview_cost_spread_decay > 1.0 ||
    !IsFinite(parameters.center_offset_weight) || parameters.center_offset_weight < 0.0 ||
    !IsFinite(parameters.smoothness_weight) || parameters.smoothness_weight < 0.0 ||
    !IsFinite(parameters.drivable_area_weight) || parameters.drivable_area_weight < 0.0 ||
    !IsFinite(parameters.obstacle_collision_weight) || parameters.obstacle_collision_weight < 0.0)
  {
    throw std::invalid_argument("planning weights must be finite and non-negative");
  }
}

bool IsUsableReferenceLane(const PlanningLane & lane)
{
  if (!lane.valid || lane.path.size() < 2U || !IsFinite(lane.heading_rad)) return false;
  for (const auto & point : lane.path) {
    if (!IsFinite(point.x) || !IsFinite(point.y)) return false;
  }
  return true;
}

bool IsReferenceInsideWhiteBoundaries(
  const PlanningLane & lane, const PlanningLane & left_boundary,
  const PlanningLane & right_boundary)
{
  if (!IsUsableReferenceLane(lane)) return false;
  const bool use_left = IsUsableReferenceLane(left_boundary);
  const bool use_right = IsUsableReferenceLane(right_boundary);
  if (!use_left && !use_right) return true;

  std::size_t compared = 0U;
  std::size_t outside = 0U;
  for (const auto & point : lane.path) {
    float64 left_y = 0.0;
    float64 right_y = 0.0;
    const bool has_left = use_left && PathYAtX(left_boundary.path, point.x, left_y);
    const bool has_right = use_right && PathYAtX(right_boundary.path, point.x, right_y);
    if (!has_left && !has_right) continue;
    ++compared;
    if ((has_left && point.y > left_y - kBoundaryClearanceM) ||
      (has_right && point.y < right_y + kBoundaryClearanceM))
    {
      ++outside;
    }
  }
  return compared == 0U || outside * 4U <= compared;
}

ReferenceLaneSelection SelectReferenceLane(
  const PerceivedLaneGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters)
{
  (void)obstacles;
  const auto is_safe = [&](const PlanningLane & lane, bool require_inside_boundaries = true) {
      if (!IsUsableReferenceLane(lane)) return false;
      PlanningLane evaluated = lane;
      evaluated.path = SampleReferencePath(lane.path, parameters);
      if (evaluated.path.size() < 2U) return false;
      if (require_inside_boundaries &&
        !IsReferenceInsideWhiteBoundaries(evaluated, lanes.white_left, lanes.white_right))
      {
        return false;
      }
      return true;
    };

  const auto select = [&](LaneSource source, const PlanningLane & input) {
      ReferenceLaneSelection result;
      result.source = source;
      result.lane = input;
      result.lane.drivable_grid = lanes.drivable_grid;
      if (source != LaneSource::kYellow) {
        result.lane.confidence = 1.0;
        result.lane.has_corner = false;
        result.lane.distance_to_corner_m = 0.0;
      }
      return result;
    };

  if (is_safe(lanes.yellow)) return select(LaneSource::kYellow, lanes.yellow);
  if (is_safe(lanes.white_center)) {
    return select(LaneSource::kWhiteCenter, lanes.white_center);
  }

  const bool line1_safe = is_safe(lanes.white_line1);
  const bool line2_safe = is_safe(lanes.white_line2);
  if (line1_safe && line2_safe) {
    if (MeanAbsoluteLateralOffset(lanes.white_line1.path) <=
      MeanAbsoluteLateralOffset(lanes.white_line2.path))
    {
      return select(LaneSource::kWhiteLine1, lanes.white_line1);
    }
    return select(LaneSource::kWhiteLine2, lanes.white_line2);
  }
  if (line1_safe) return select(LaneSource::kWhiteLine1, lanes.white_line1);
  if (line2_safe) return select(LaneSource::kWhiteLine2, lanes.white_line2);

  // Derived driving paths can disappear in tight corners even while an outer white
  // boundary remains visible. In that case, track the boundary itself. Boundary
  // references intentionally skip the inside-boundary clearance check, while retaining
  // path validity. Obstacle feasibility is evaluated by the local planner.
  const bool left_safe = is_safe(lanes.white_left, false);
  const bool right_safe = is_safe(lanes.white_right, false);
  if (left_safe && right_safe) {
    if (MeanAbsoluteLateralOffset(lanes.white_left.path) <=
      MeanAbsoluteLateralOffset(lanes.white_right.path))
    {
      return select(LaneSource::kWhiteLeft, lanes.white_left);
    }
    return select(LaneSource::kWhiteRight, lanes.white_right);
  }
  if (left_safe) return select(LaneSource::kWhiteLeft, lanes.white_left);
  if (right_safe) return select(LaneSource::kWhiteRight, lanes.white_right);
  return {};
}

PlanningLane SmoothReferenceLane(
  const PlanningLane & reference_lane, const PerceivedLaneGeometry & lanes,
  const std::vector<Obstacle2D> & obstacles, const PlanningParameters & parameters)
{
  if (!IsUsableReferenceLane(reference_lane) || reference_lane.path.size() < 3U) {
    return reference_lane;
  }

  PlanningLane result = reference_lane;
  result.path = ChaikinSmooth(reference_lane.path, 2U);
  result.path = SampleReferencePath(result.path, parameters);
  if (result.path.size() < 2U ||
    !IsReferenceInsideWhiteBoundaries(result, lanes.white_left, lanes.white_right) ||
    IsPathCollision(result.path, obstacles, parameters))
  {
    return reference_lane;
  }

  // 격자가 유효하면 smoothing이 원본보다 주행불가능 셀을 더 침범하지 못하게 한다.
  if (IsDrivableGridValid(lanes.drivable_grid)) {
    const auto original = SampleReferencePath(reference_lane.path, parameters);
    if (CountNonDrivablePathPoints(result.path, lanes.drivable_grid) >
      CountNonDrivablePathPoints(original, lanes.drivable_grid))
    {
      return reference_lane;
    }
  }
  result.drivable_grid = lanes.drivable_grid;
  return result;
}

// 주행가능영역 격자 메타데이터와 배열 크기가 서로 일치하는지 검사한다.
// ==================== 주행가능영역 비용 ====================
bool IsDrivableGridValid(const DrivableGrid & grid)
{
  return IsFinite(grid.resolution_m) && grid.resolution_m > 0.0 &&
    IsFinite(grid.x_min_m) && IsFinite(grid.y_min_m) && grid.width > 0U && grid.height > 0U &&
    grid.data.size() == grid.width * grid.height;
}

// base_link 미터 좌표를 주행가능영역의 정수 격자 좌표로 변환한다.
bool WorldToDrivableGrid(
  const Point2D & point, const DrivableGrid & grid,
  std::size_t & x_index, std::size_t & y_index)
{
  if (!IsDrivableGridValid(grid) || !IsFinite(point.x) || !IsFinite(point.y)) return false;
  const auto grid_x = static_cast<long long>(std::floor(
    (point.x - grid.x_min_m) / grid.resolution_m));
  const auto grid_y = static_cast<long long>(std::floor(
    (point.y - grid.y_min_m) / grid.resolution_m));
  if (grid_x < 0 || grid_y < 0 ||
    grid_x >= static_cast<long long>(grid.width) ||
    grid_y >= static_cast<long long>(grid.height)) return false;
  x_index = static_cast<std::size_t>(grid_x);
  y_index = static_cast<std::size_t>(grid_y);
  return true;
}

// 후보 경로에서 주행불가능 셀 또는 격자 밖에 놓인 점의 개수를 센다.
std::size_t CountNonDrivablePathPoints(
  const std::vector<Point2D> & path, const DrivableGrid & grid)
{
  std::size_t violation_count = 0U;
  for (const auto & point : path) {
    std::size_t x_index = 0U;
    std::size_t y_index = 0U;
    if (!WorldToDrivableGrid(point, grid, x_index, y_index)) {
      ++violation_count;
      continue;
    }
    const std::size_t index = y_index * grid.width + x_index;
    if (grid.data[index] != 0) ++violation_count;
  }
  return violation_count;
}

// 후보 경로점이 주행불가능 셀 또는 격자 밖에 놓인 비율만큼 높은 비용을 계산한다.
float64 CalculateDrivableAreaCost(
  const std::vector<Point2D> & path, const DrivableGrid & grid,
  const PlanningParameters & parameters)
{
  if (path.empty() || !IsDrivableGridValid(grid)) return parameters.drivable_area_weight;
  const std::size_t violation_count = CountNonDrivablePathPoints(path, grid);
  return parameters.drivable_area_weight * static_cast<float64>(violation_count) /
         static_cast<float64>(path.size());
}

// 인지 기준 경로를 계획 거리 안에서 일정한 호 길이 간격의 점으로 다시 샘플링한다.
// ==================== 후보 경로 생성 ====================
std::vector<Point2D> SampleReferencePath(
  const std::vector<Point2D> & reference_path, const PlanningParameters & parameters)
{
  std::vector<Point2D> sampled;
  if (reference_path.size() < 2U) {
    return sampled;
  }
  sampled.push_back(reference_path.front());
  float64 next_distance = parameters.path_sample_spacing_m;
  float64 traversed = 0.0;
  for (std::size_t index = 0; index + 1U < reference_path.size(); ++index) {
    const Point2D & start = reference_path[index];
    const Point2D & end = reference_path[index + 1U];
    const float64 dx = end.x - start.x;
    const float64 dy = end.y - start.y;
    const float64 length = Normalize2D(dx, dy);
    if (length <= std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED)) {
      continue;
    }
    while (next_distance <= std::min(traversed + length, parameters.planning_horizon_m)) {
      const float64 ratio = (next_distance - traversed) / length;
      sampled.push_back(Point2D{start.x + ratio * dx, start.y + ratio * dy});
      next_distance += parameters.path_sample_spacing_m;
    }
    traversed += length;
    if (traversed >= parameters.planning_horizon_m) {
      break;
    }
  }
  if (sampled.size() == 1U && reference_path.size() >= 2U) {
    sampled.push_back(reference_path[1U]);
  }
  return sampled;
}

ObstaclePathRelation ProjectObstacleToPath(
  const Obstacle2D & obstacle, const std::vector<Point2D> & reference_path)
{
  ObstaclePathRelation closest;
  if (!IsFinite(obstacle.x) || !IsFinite(obstacle.y) ||
    !IsFinite(obstacle.radius) || obstacle.radius < 0.0 || obstacle.x <= 0.0 ||
    reference_path.size() < 2U)
  {
    return closest;
  }

  float64 best_distance_squared = std::numeric_limits<float64>::infinity();
  float64 traversed = 0.0;
  for (std::size_t index = 0; index + 1U < reference_path.size(); ++index) {
    const auto & first = reference_path[index];
    const auto & second = reference_path[index + 1U];
    const float64 dx = second.x - first.x;
    const float64 dy = second.y - first.y;
    const float64 length_squared = dx * dx + dy * dy;
    if (length_squared <= c_MIN_SEGMENT_LENGTH_SQUARED) continue;
    const float64 length = std::sqrt(length_squared);
    const float64 ratio = ClampValue(
      ((obstacle.x - first.x) * dx + (obstacle.y - first.y) * dy) / length_squared,
      0.0, 1.0);
    const Point2D projection{first.x + ratio * dx, first.y + ratio * dy};
    const float64 error_x = obstacle.x - projection.x;
    const float64 error_y = obstacle.y - projection.y;
    const float64 distance_squared = error_x * error_x + error_y * error_y;
    if (distance_squared < best_distance_squared) {
      best_distance_squared = distance_squared;
      closest.valid = true;
      closest.obstacle_id = obstacle.id;
      closest.longitudinal_m = traversed + ratio * length;
      closest.lateral_m = (-dy * error_x + dx * error_y) / length;
      closest.projection = projection;
    }
    traversed += length;
  }
  return closest;
}

bool IsCandidateWithinWhiteBoundaries(
  const std::vector<Point2D> & path, const PlanningLane & left_boundary,
  const PlanningLane & right_boundary, float64 allowed_overrun_m)
{
  if (path.size() < 2U || !IsFinite(allowed_overrun_m) || allowed_overrun_m < 0.0) {
    return false;
  }
  const bool use_left = IsUsableReferenceLane(left_boundary);
  const bool use_right = IsUsableReferenceLane(right_boundary);
  if (!use_left && !use_right) return true;

  std::size_t compared = 0U;
  std::size_t violations = 0U;
  for (const auto & point : path) {
    float64 left_y = 0.0;
    float64 right_y = 0.0;
    const bool has_left = use_left && PathYAtX(left_boundary.path, point.x, left_y);
    const bool has_right = use_right && PathYAtX(right_boundary.path, point.x, right_y);
    if (!has_left && !has_right) continue;
    ++compared;
    if ((has_left && point.y > left_y + allowed_overrun_m) ||
      (has_right && point.y < right_y - allowed_overrun_m))
    {
      ++violations;
    }
  }
  return compared == 0U || violations * 4U <= compared;
}

// 기준 경로의 법선 방향으로 5차 smooth-step 횡이동을 적용해 후보 경로 하나를 만든다.
std::vector<Point2D> CalculateCandidatePath(
  const std::vector<Point2D> & sampled_reference, float64 lateral_offset_m,
  float64 lateral_shift_length_m)
{
  std::vector<Point2D> candidate;
  if (sampled_reference.size() < 2U || !IsFinite(lateral_offset_m) ||
    !IsFinite(lateral_shift_length_m) || lateral_shift_length_m <= 0.0) {
    return candidate;
  }
  std::vector<float64> accumulated(sampled_reference.size(), 0.0);
  for (std::size_t index = 1; index < sampled_reference.size(); ++index) {
    accumulated[index] = accumulated[index - 1U] + Normalize2D(
      sampled_reference[index].x - sampled_reference[index - 1U].x,
      sampled_reference[index].y - sampled_reference[index - 1U].y);
  }
  const float64 total_length = accumulated.back();
  if (total_length <= std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED)) {
    return candidate;
  }
  const float64 effective_shift_length = std::min(total_length, lateral_shift_length_m);
  candidate.reserve(sampled_reference.size());
  for (std::size_t index = 0; index < sampled_reference.size(); ++index) {
    const std::size_t previous = index == 0U ? 0U : index - 1U;
    const std::size_t next = index + 1U < sampled_reference.size() ? index + 1U : index;
    const float64 tangent_x = sampled_reference[next].x - sampled_reference[previous].x;
    const float64 tangent_y = sampled_reference[next].y - sampled_reference[previous].y;
    const float64 tangent_length = Normalize2D(tangent_x, tangent_y);
    if (tangent_length <= std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED)) {
      return {};
    }
    const float64 applied_offset = lateral_offset_m * SmoothStep(accumulated[index] / effective_shift_length);
    candidate.push_back(Point2D{
      sampled_reference[index].x - tangent_y / tangent_length * applied_offset,
      sampled_reference[index].y + tangent_x / tangent_length * applied_offset});
  }
  return candidate;
}

std::vector<Point2D> CalculateCandidatePath(
  const std::vector<Point2D> & sampled_reference, float64 lateral_offset_m)
{
  return CalculateCandidatePath(
    sampled_reference, lateral_offset_m, std::numeric_limits<float64>::max());
}

std::vector<Point2D> CalculateEgoAnchoredCandidatePath(
  const std::vector<Point2D> & sampled_reference, float64 lateral_offset_m,
  float64 transition_length_m, float64 planning_horizon_m,
  float64 sample_spacing_m)
{
  if (sampled_reference.size() < 2U || !IsFinite(lateral_offset_m) ||
    !IsFinite(transition_length_m) || transition_length_m <= 0.0 ||
    !IsFinite(planning_horizon_m) || planning_horizon_m <= 0.0 ||
    !IsFinite(sample_spacing_m) || sample_spacing_m <= 0.0)
  {
    return {};
  }

  float64 reference_length = 0.0;
  std::vector<float64> accumulated(sampled_reference.size(), 0.0);
  for (std::size_t index = 1U; index < sampled_reference.size(); ++index) {
    reference_length += Normalize2D(
      sampled_reference[index].x - sampled_reference[index - 1U].x,
      sampled_reference[index].y - sampled_reference[index - 1U].y);
    accumulated[index] = reference_length;
  }
  if (reference_length <= std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED)) return {};

  const float64 effective_transition = std::min(transition_length_m, reference_length);
  PathPose target_reference_pose;
  if (!PathPoseAtDistance(sampled_reference, effective_transition, target_reference_pose)) return {};
  const Point2D target = OffsetPosePosition(target_reference_pose, lateral_offset_m);
  const float64 chord_length = Normalize2D(target.x, target.y);
  if (chord_length <= std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED)) return {};

  const std::size_t transition_segments = std::max<std::size_t>(
    2U, static_cast<std::size_t>(std::ceil(chord_length / sample_spacing_m)));
  std::vector<Point2D> candidate;
  candidate.reserve(transition_segments + sampled_reference.size() + 1U);
  for (std::size_t index = 0U; index <= transition_segments; ++index) {
    candidate.push_back(QuinticHermitePoint(
      target, target_reference_pose.tangent_x, target_reference_pose.tangent_y,
      chord_length, static_cast<float64>(index) / static_cast<float64>(transition_segments)));
  }

  for (std::size_t index = 1U; index < sampled_reference.size(); ++index) {
    if (accumulated[index] <= effective_transition + 1.0e-8) continue;
    const std::size_t previous = index - 1U;
    const std::size_t next = index + 1U < sampled_reference.size() ? index + 1U : index;
    const float64 tangent_x = sampled_reference[next].x - sampled_reference[previous].x;
    const float64 tangent_y = sampled_reference[next].y - sampled_reference[previous].y;
    const float64 tangent_length = Normalize2D(tangent_x, tangent_y);
    if (tangent_length <= std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED)) continue;
    candidate.push_back(Point2D{
      sampled_reference[index].x - tangent_y / tangent_length * lateral_offset_m,
      sampled_reference[index].y + tangent_x / tangent_length * lateral_offset_m});
  }
  return TrimPathToLength(candidate, planning_horizon_m);
}

// 윤태 팀원의 IsCollision 함수를 각 후보 경로점에 호출해 충돌 후보를 폐기한다.
// ==================== 후보 경로 평가·선택 ====================
bool IsPathCollision(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters)
{
  (void)parameters;
  if (path.size() < 2U) {
    return true;
  }
  for (const auto & obstacle : obstacles) {
    if (!IsFinite(obstacle.x) || !IsFinite(obstacle.y) ||
      !IsFinite(obstacle.radius) || obstacle.radius < 0.0)
    {
      return true;
    }
    for (const auto & point : path) {
      // IsCollision()은 base_link 원점에 놓인 차량과 장애물의 거리를 검사하므로,
      // 후보 경로점을 임시 원점으로 삼은 상대 장애물 좌표를 전달한다.
      Obstacle2D relative_obstacle = obstacle;
      relative_obstacle.x -= point.x;
      relative_obstacle.y -= point.y;
      if (IsCollision(relative_obstacle)) {
        return true;
      }
    }
  }
  return false;
}

// 각 경로점이 하나 이상의 장애물 원과 겹치는지 검사해 중복 없이 센다.
std::size_t CountCollidingPathPoints(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles)
{
  for (const auto & obstacle : obstacles) {
    if (!IsFinite(obstacle.x) || !IsFinite(obstacle.y) ||
      !IsFinite(obstacle.radius) || obstacle.radius < 0.0)
    {
      return path.size();
    }
  }

  std::size_t collision_count = 0U;
  for (const auto & point : path) {
    for (const auto & obstacle : obstacles) {
      Obstacle2D relative_obstacle = obstacle;
      relative_obstacle.x -= point.x;
      relative_obstacle.y -= point.y;
      if (IsCollision(relative_obstacle)) {
        ++collision_count;
        break;
      }
    }
  }
  return collision_count;
}

// 충돌한 경로점의 비율에 YAML 가중치를 곱해 연속적인 장애물 비용을 만든다.
float64 CalculateObstacleCollisionCost(
  std::size_t collision_count, std::size_t path_point_count,
  const PlanningParameters & parameters)
{
  if (path_point_count == 0U) return parameters.obstacle_collision_weight;
  return parameters.obstacle_collision_weight * static_cast<float64>(collision_count) /
         static_cast<float64>(path_point_count);
}

// 중앙선 이탈·방향 변화·주행가능영역·장애물 충돌 비용을 합산한다.
float64 CalculatePathCost(
  const std::vector<Point2D> & path, float64 lateral_offset_m, float64 drivable_area_cost,
  float64 obstacle_collision_cost,
  const PlanningParameters & parameters)
{
  float64 heading_change = 0.0;
  for (std::size_t index = 1; index + 1U < path.size(); ++index) {
    const float64 first_heading = std::atan2(
      path[index].y - path[index - 1U].y, path[index].x - path[index - 1U].x);
    const float64 second_heading = std::atan2(
      path[index + 1U].y - path[index].y, path[index + 1U].x - path[index].x);
    heading_change += std::abs(NormalizeAngle(second_heading - first_heading));
  }
  return parameters.center_offset_weight * std::abs(lateral_offset_m) +
         parameters.smoothness_weight * heading_change + drivable_area_cost +
         obstacle_collision_cost;
}

// 장애물의 경로 기준 좌우와 흰 경계 허용 범위를 반영해 최소비용 후보를 선택한다.
PlanningResult PlanLocalPathWithPreviewCosts(
  const PlanningLane & reference_lane, const PerceivedLaneGeometry & lanes,
  const std::vector<Obstacle2D> & obstacles, const PlanningParameters & parameters,
  const std::vector<float64> & preview_collision_costs, int preferred_avoidance_direction)
{
  PlanningResult result;
  result.candidate_count = parameters.candidate_path_count;
  if (!reference_lane.valid || reference_lane.path.size() < 2U) return result;
  for (const auto & point : reference_lane.path) {
    if (!IsFinite(point.x) || !IsFinite(point.y)) return result;
  }

  const auto sampled = SampleReferencePath(reference_lane.path, parameters);
  if (sampled.size() < 2U) return result;

  float64 closest_longitudinal = std::numeric_limits<float64>::infinity();
  for (const auto & obstacle : obstacles) {
    auto relation = ProjectObstacleToPath(obstacle, sampled);
    relation.longitudinal_m += Normalize2D(
      sampled.front().x, sampled.front().y);
    if (!relation.valid || relation.longitudinal_m > parameters.planning_horizon_m ||
      std::abs(relation.lateral_m) > parameters.obstacle_path_influence_m + obstacle.radius)
    {
      continue;
    }
    if (relation.longitudinal_m < closest_longitudinal) {
      closest_longitudinal = relation.longitudinal_m;
      result.blocking_obstacle = relation;
    }
  }

  if (result.blocking_obstacle.valid) {
    constexpr float64 kSideEpsilonM = 1.0e-3;
    if (result.blocking_obstacle.lateral_m > kSideEpsilonM) {
      result.preferred_avoidance_direction = -1;
    } else if (result.blocking_obstacle.lateral_m < -kSideEpsilonM) {
      result.preferred_avoidance_direction = 1;
    } else {
      float64 left_y = 0.0;
      float64 right_y = 0.0;
      const bool has_left = IsUsableReferenceLane(lanes.white_left) &&
        PathYAtX(lanes.white_left.path, result.blocking_obstacle.projection.x, left_y);
      const bool has_right = IsUsableReferenceLane(lanes.white_right) &&
        PathYAtX(lanes.white_right.path, result.blocking_obstacle.projection.x, right_y);
      const float64 left_space = has_left ?
        left_y - result.blocking_obstacle.projection.y : 0.0;
      const float64 right_space = has_right ?
        result.blocking_obstacle.projection.y - right_y : 0.0;
      result.preferred_avoidance_direction = left_space > right_space ? 1 : -1;
    }
  }
  if (preferred_avoidance_direction == -1 || preferred_avoidance_direction == 1) {
    result.preferred_avoidance_direction = preferred_avoidance_direction;
  }

  float64 shift_length = parameters.planning_horizon_m;
  if (result.blocking_obstacle.valid) {
    shift_length = ClampValue(
      result.blocking_obstacle.longitudinal_m - parameters.obstacle_preparation_distance_m,
      parameters.minimum_lateral_shift_length_m, parameters.planning_horizon_m);
  }

  const int half = static_cast<int>(parameters.candidate_path_count / 2U);
  float64 best_cost = std::numeric_limits<float64>::infinity();
  for (int sample = -half; sample <= half; ++sample) {
    const float64 offset = static_cast<float64>(sample) * parameters.lateral_sample_spacing_m;
    const auto candidate = CalculateEgoAnchoredCandidatePath(
      sampled, offset, shift_length, parameters.planning_horizon_m,
      parameters.path_sample_spacing_m);
    CandidatePath candidate_debug;
    candidate_debug.path = candidate;
    candidate_debug.lateral_offset_m = offset;
    candidate_debug.boundary_violation = !IsCandidateWithinWhiteBoundaries(
      candidate, lanes.white_left, lanes.white_right, parameters.boundary_overrun_m);
    const std::size_t collision_count = CountCollidingPathPoints(candidate, obstacles);
    candidate_debug.obstacle_collision_ratio = candidate.empty() ? 1.0 :
      static_cast<float64>(collision_count) / static_cast<float64>(candidate.size());
    candidate_debug.obstacle_collision_cost = CalculateObstacleCollisionCost(
      collision_count, candidate.size(), parameters);
    candidate_debug.collision = candidate.size() < 2U || collision_count > 0U;
    candidate_debug.drivable_area_cost = CalculateDrivableAreaCost(
      candidate, reference_lane.drivable_grid, parameters);
    candidate_debug.cost = CalculatePathCost(
      candidate, offset, candidate_debug.drivable_area_cost,
      candidate_debug.obstacle_collision_cost, parameters);
    const std::size_t candidate_index = static_cast<std::size_t>(sample + half);
    float64 spread_preview_cost = 0.0;
    for (std::size_t preview_index = 0U; preview_index < preview_collision_costs.size(); ++preview_index) {
      const float64 preview_cost = preview_collision_costs[preview_index];
      if (!IsFinite(preview_cost) || preview_cost <= 0.0) continue;
      const std::size_t index_distance = candidate_index > preview_index ?
        candidate_index - preview_index : preview_index - candidate_index;
      if (index_distance > parameters.preview_cost_spread_candidates) continue;
      spread_preview_cost = std::max(spread_preview_cost, preview_cost * std::pow(
        parameters.preview_cost_spread_decay, static_cast<float64>(index_distance)));
    }
    candidate_debug.cost += spread_preview_cost;
    if (result.preferred_avoidance_direction != 0 &&
      sample * result.preferred_avoidance_direction <= 0)
    {
      candidate_debug.cost += parameters.avoidance_direction_weight;
    }
    result.candidates.push_back(candidate_debug);
    const bool safe = !candidate_debug.collision && !candidate_debug.boundary_violation;
    if (safe) ++result.collision_free_count;
    if (safe && candidate_debug.cost < best_cost) {
      best_cost = candidate_debug.cost;
      result.status = PlanningStatus::kPlanned;
      result.selected_lateral_offset_m = offset;
      result.selected_lane = reference_lane;
      result.selected_lane.path = candidate;
      result.selected_lane.valid = true;
    }
  }
  if (!result.valid()) result.status = PlanningStatus::kNoSafePath;
  return result;
}

PlanningResult PlanLocalPath(
  const PlanningLane & reference_lane, const PerceivedLaneGeometry & lanes,
  const std::vector<Obstacle2D> & obstacles, const PlanningParameters & parameters)
{
  return PlanLocalPathWithPreviewCosts(reference_lane, lanes, obstacles, parameters, {}, 0);
}

PlanningResult PlanLocalPath(
  const PlanningLane & reference_lane, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters)
{
  return PlanLocalPath(reference_lane, PerceivedLaneGeometry{}, obstacles, parameters);
}
