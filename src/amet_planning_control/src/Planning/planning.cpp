#include "Planning/planning.hpp"
#include "CollisionCheck/collision_check.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

using namespace std;

namespace
{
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
  if (!IsFinite(parameters.center_offset_weight) || parameters.center_offset_weight < 0.0 ||
    !IsFinite(parameters.smoothness_weight) || parameters.smoothness_weight < 0.0 ||
    !IsFinite(parameters.drivable_area_weight) || parameters.drivable_area_weight < 0.0 ||
    !IsFinite(parameters.obstacle_collision_weight) || parameters.obstacle_collision_weight < 0.0 ||
    !IsFinite(parameters.obstacle_preview_horizon_m) ||
    parameters.obstacle_preview_horizon_m <= 0.0 ||
    !IsFinite(parameters.corner_candidate_horizon_m) ||
    parameters.corner_candidate_horizon_m < parameters.planning_horizon_m ||
    !IsFinite(parameters.preview_cost_spread_decay) ||
    parameters.preview_cost_spread_decay < 0.0 || parameters.preview_cost_spread_decay > 1.0)
  {
    throw std::invalid_argument("planning weights must be finite and non-negative");
  }
}

bool ShouldRunLocalPlanner(
  const std::vector<Point2D> & reference_path,
  const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters)
{
  if (reference_path.size() < 2U || obstacles.empty()) return false;
  PlanningParameters preview_parameters = parameters;
  preview_parameters.planning_horizon_m = parameters.obstacle_preview_horizon_m;
  const std::vector<Point2D> preview_path = SampleReferencePath(
    reference_path, preview_parameters);
  return CountCollidingPathPoints(preview_path, obstacles) > 0U;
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

// 차량 최근접 투영점부터 시작하는 전역 기준 경로를 일정한 호 길이 간격으로 샘플링한다.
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

// 기준 경로의 법선 방향으로 5차 smooth-step 횡이동을 적용해 후보 경로 하나를 만든다.
std::vector<Point2D> CalculateCandidatePath(
  const std::vector<Point2D> & sampled_reference, float64 lateral_offset_m)
{
  std::vector<Point2D> candidate;
  if (sampled_reference.size() < 2U || !IsFinite(lateral_offset_m)) {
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
    const float64 applied_offset = lateral_offset_m * SmoothStep(accumulated[index] / total_length);
    candidate.push_back(Point2D{
      sampled_reference[index].x - tangent_y / tangent_length * applied_offset,
      sampled_reference[index].y + tangent_x / tangent_length * applied_offset});
  }
  return candidate;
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

bool IsCandidateSwitchWorthwhile(
  float64 current_cost,
  float64 proposed_cost,
  float64 cost_margin)
{
  return IsFinite(current_cost) && IsFinite(proposed_cost) && IsFinite(cost_margin) &&
    cost_margin >= 0.0 && current_cost - proposed_cost > cost_margin;
}

// 횡방향 후보마다 비용을 계산하고 충돌 후보도 폐기하지 않은 채 최소비용 경로를 선택한다.
PlanningResult PlanLocalPathWithPreviewCosts(
  const PlanningLane & reference_lane, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters,
  const std::vector<float64> & preview_collision_costs)
{
  PlanningResult result;
  result.candidate_count = parameters.candidate_path_count;
  if (!reference_lane.valid || reference_lane.path.size() < 2U) {
    return result;
  }
  for (const auto & point : reference_lane.path) {
    if (!IsFinite(point.x) || !IsFinite(point.y)) {
      return result;
    }
  }
  const auto sampled = SampleReferencePath(reference_lane.path, parameters);
  if (sampled.size() < 2U) {
    return result;
  }
  const int half = static_cast<int>(parameters.candidate_path_count / 2U);
  float64 best_cost = std::numeric_limits<float64>::infinity();
  for (int sample = -half; sample <= half; ++sample) {
    const float64 offset = static_cast<float64>(sample) * parameters.lateral_sample_spacing_m;
    const auto candidate = CalculateCandidatePath(sampled, offset);
    CandidatePath candidate_debug;
    candidate_debug.path = candidate;
    candidate_debug.lateral_offset_m = offset;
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
    for (std::size_t preview_index = 0U;
      preview_index < preview_collision_costs.size(); ++preview_index)
    {
      if (!IsFinite(preview_collision_costs[preview_index]) ||
        preview_collision_costs[preview_index] <= 0.0)
      {
        continue;
      }
      const std::size_t index_distance = candidate_index > preview_index ?
        candidate_index - preview_index : preview_index - candidate_index;
      if (index_distance > parameters.preview_cost_spread_candidates) continue;
      const float64 propagated_cost = preview_collision_costs[preview_index] *
        std::pow(parameters.preview_cost_spread_decay, static_cast<float64>(index_distance));
      spread_preview_cost = std::max(spread_preview_cost, propagated_cost);
    }
    candidate_debug.cost += spread_preview_cost;
    result.candidates.push_back(candidate_debug);
    if (!candidate_debug.collision) ++result.collision_free_count;
    const float64 cost = candidate_debug.cost;
    if (cost < best_cost) {
      best_cost = cost;
      result.status = PlanningStatus::kPlanned;
      result.selected_lateral_offset_m = offset;
      result.selected_lane = reference_lane;
      result.selected_lane.path = candidate;
      result.selected_lane.valid = true;
    }
  }
  if (!result.valid()) {
    result.status = PlanningStatus::kNoSafePath;
  }
  return result;
}

PlanningResult PlanLocalPath(
  const PlanningLane & reference_lane, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters)
{
  return PlanLocalPathWithPreviewCosts(reference_lane, obstacles, parameters, {});
}
