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


float64 MeanAbsoluteLateralOffset(const std::vector<Point2D> & path)
{
  if (path.empty()) {return std::numeric_limits<float64>::infinity();}
  float64 total = 0.0;
  for (const auto & point : path) {
    total += std::abs(point.y);
  }
  return total / static_cast<float64>(path.size());
}

// Chaikin corner cutting을 반복해 입력 polyline의 급격한 방향 변화를 완화한다.
// 첫점과 끝점은 유지해 차량 앞의 경로 시작점과 planning horizon이 움직이지 않게 한다.
}  // namespace

// YAML 후보 경로 설정의 홀수 개수·양수 거리·비음수 비용을 시작 전에 검사한다.
// ==================== 플래닝 파라미터 검증 ====================
void RequirePositive(float64 value, const char * name)
{
  if (!IsFinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be finite and positive");
  }
}

bool PathYAtX(const std::vector<Point2D> & path, float64 x, float64 & y)
{
  for (std::size_t index = 0; index + 1U < path.size(); ++index) {
    const auto & first = path[index];
    const auto & second = path[index + 1U];
    const float64 minimum_x = std::min(first.x, second.x);
    const float64 maximum_x = std::max(first.x, second.x);
    if (x < minimum_x || x > maximum_x || maximum_x - minimum_x <= 1.0e-8) {continue;}
    const float64 ratio = (x - first.x) / (second.x - first.x);
    y = first.y + ratio * (second.y - first.y);
    return IsFinite(y);
  }
  return false;
}

void ValidatePlanningParameters(const PlanningParameters & parameters)
{
  if (parameters.candidate_path_count < 1U || parameters.candidate_path_count % 2U == 0U) {
    throw std::invalid_argument("candidate_path_count must be a positive odd number");
  }
  RequirePositive(parameters.lateral_sample_spacing_m, "lateral_sample_spacing_m");
  RequirePositive(parameters.planning_horizon_m, "planning_horizon_m");
  RequirePositive(parameters.path_sample_spacing_m, "path_sample_spacing_m");
  if (!IsFinite(parameters.boundary_overrun_m) || parameters.boundary_overrun_m < 0.0 ||
    !IsFinite(parameters.avoidance_direction_weight) ||
    parameters.avoidance_direction_weight < 0.0 ||
    !IsFinite(parameters.obstacle_path_influence_m) || parameters.obstacle_path_influence_m < 0.0 ||
    !IsFinite(parameters.obstacle_preparation_distance_m) ||
    parameters.obstacle_preparation_distance_m < 0.0 ||
    !IsFinite(parameters.minimum_lateral_shift_length_m) ||
    parameters.minimum_lateral_shift_length_m <= 0.0 ||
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
  RequirePositive(parameters.vehicle_half_length_m, "vehicle_half_length_m");
  RequirePositive(parameters.vehicle_half_width_m, "vehicle_half_width_m");
  RequirePositive(parameters.avoidance_activation_x_m, "avoidance_activation_x_m");
  RequirePositive(parameters.obstacle_match_distance_m, "obstacle_match_distance_m");
  if (!IsFinite(parameters.clearance_margin_m) || parameters.clearance_margin_m < 0.0 ||
    parameters.avoidance_confirm_frames < 1U || parameters.pass_confirm_frames < 1U)
  {
    throw std::invalid_argument("invalid obstacle avoidance geometry or confirmation count");
  }
}

bool IsUsableReferenceLane(const PlanningLane & lane)
{
  if (!lane.valid || lane.path.size() < 2U || !IsFinite(lane.heading_rad)) {return false;}
  for (const auto & point : lane.path) {
    if (!IsFinite(point.x) || !IsFinite(point.y)) {return false;}
  }
  return true;
}

bool IsReferenceInsideWhiteBoundaries(
  const PlanningLane & lane, const PlanningLane & left_boundary,
  const PlanningLane & right_boundary)
{
  if (!IsUsableReferenceLane(lane)) {return false;}
  const bool use_left = IsUsableReferenceLane(left_boundary);
  const bool use_right = IsUsableReferenceLane(right_boundary);
  if (!use_left && !use_right) {return true;}

  std::size_t compared = 0U;
  std::size_t outside = 0U;
  for (const auto & point : lane.path) {
    float64 left_y = 0.0;
    float64 right_y = 0.0;
    const bool has_left = use_left && PathYAtX(left_boundary.path, point.x, left_y);
    const bool has_right = use_right && PathYAtX(right_boundary.path, point.x, right_y);
    if (!has_left && !has_right) {continue;}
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
  if (!IsDrivableGridValid(grid) || !IsFinite(point.x) || !IsFinite(point.y)) {return false;}
  const auto grid_x = static_cast<long long>(std::floor(
      (point.x - grid.x_min_m) / grid.resolution_m));
  const auto grid_y = static_cast<long long>(std::floor(
      (point.y - grid.y_min_m) / grid.resolution_m));
  if (grid_x < 0 || grid_y < 0 ||
    grid_x >= static_cast<long long>(grid.width) ||
    grid_y >= static_cast<long long>(grid.height)) {return false;}
  x_index = static_cast<std::size_t>(grid_x);
  y_index = static_cast<std::size_t>(grid_y);
  return true;
}

// 후보 경로에서 주행불가능 셀 또는 격자 밖에 놓인 점의 개수를 센다.

// 후보 경로점이 주행불가능 셀 또는 격자 밖에 놓인 비율만큼 높은 비용을 계산한다.

// 인지 기준 경로를 계획 거리 안에서 일정한 호 길이 간격의 점으로 다시 샘플링한다.
// ==================== 후보 경로 생성 ====================


// 기준 경로의 법선 방향으로 5차 smooth-step 횡이동을 적용해 후보 경로 하나를 만든다.


// 윤태 팀원의 IsCollision 함수를 각 후보 경로점에 호출해 충돌 후보를 폐기한다.
// ==================== 후보 경로 평가·선택 ====================

// 각 경로점이 하나 이상의 장애물 원과 겹치는지 검사해 중복 없이 센다.

// 충돌한 경로점의 비율에 YAML 가중치를 곱해 연속적인 장애물 비용을 만든다.

// 중앙선 이탈·방향 변화·주행가능영역·장애물 충돌 비용을 합산한다.

// 장애물의 경로 기준 좌우와 흰 경계 허용 범위를 반영해 최소비용 후보를 선택한다.
