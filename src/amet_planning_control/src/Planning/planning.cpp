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

void RequirePositive(float64 value, const char * name)
{
  if (!IsFinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be finite and positive");
  }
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

// 참고용으로 남긴다: 다섯 경로 자체가 이미 한 코리도의 평행 이동이라
// PickLane 은 이 함수를 쓰지 않는다. x 를 키로 y 를 찾는 PathYAtX 는 경로가
// 90도에 가깝게 꺾여 x 가 더 이상 단조가 아닌 구간에서 엉뚱한 세그먼트와
// 비교하기 쉽다 — merge_logic 이 곡선에서 멈추던 원인이 이것이었다.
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

float64 MeanAbsoluteLateralOffset(const std::vector<Point2D> & path)
{
  if (path.empty()) return std::numeric_limits<float64>::infinity();
  float64 total = 0.0;
  for (const auto & point : path) total += std::abs(point.y);
  return total / static_cast<float64>(path.size());
}
