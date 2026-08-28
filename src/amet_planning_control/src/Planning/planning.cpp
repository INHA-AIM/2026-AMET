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
constexpr float64 kEnvelopeToleranceM = 1.0e-6;

}  // namespace

// YAML 후보 경로 설정의 홀수 개수·양수 거리·비음수 비용을 시작 전에 검사한다.
// ==================== 플래닝 파라미터 검증 ====================
void RequirePositive(float64 value, const char * name)
{
  if (!IsFinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be finite and positive");
  }
}

Point2D SamplePathAtRatio(const std::vector<Point2D> & path, float64 ratio)
{
  if (path.empty()) {return {};}
  if (path.size() == 1U) {return path.front();}
  const float64 position = std::clamp(ratio, 0.0, 1.0) *
    static_cast<float64>(path.size() - 1U);
  const std::size_t first_index = std::min<std::size_t>(
    static_cast<std::size_t>(std::floor(position)), path.size() - 2U);
  const float64 local_ratio = position - static_cast<float64>(first_index);
  const auto & first = path[first_index];
  const auto & second = path[first_index + 1U];
  return {
    first.x + local_ratio * (second.x - first.x),
    first.y + local_ratio * (second.y - first.y)};
}

bool FootprintFitsAt(
  const Point2D & centre, float64 tangent_x, float64 tangent_y,
  const Point2D & left, const Point2D & right,
  const PlanningParameters & parameters)
{
  const float64 tangent_length = std::hypot(tangent_x, tangent_y);
  const float64 across_x = left.x - right.x;
  const float64 across_y = left.y - right.y;
  const float64 road_width = std::hypot(across_x, across_y);
  if (tangent_length <= 1.0e-8 || road_width <= 1.0e-8) {return false;}

  const float64 tx = tangent_x / tangent_length;
  const float64 ty = tangent_y / tangent_length;
  const float64 nx = across_x / road_width;
  const float64 ny = across_y / road_width;
  const float64 centre_from_right = (centre.x - right.x) * nx + (centre.y - right.y) * ny;
  const float64 centre_from_left = (left.x - centre.x) * nx + (left.y - centre.y) * ny;
  const float64 body_extent =
    parameters.vehicle_half_length_m * std::abs(tx * nx + ty * ny) +
    parameters.vehicle_half_width_m * std::abs(-ty * nx + tx * ny);
  const float64 required = body_extent + parameters.road_edge_margin_m;
  return centre_from_right + kEnvelopeToleranceM >= required &&
         centre_from_left + kEnvelopeToleranceM >= required;
}

bool SegmentInsideEnvelope(
  const Point2D & from, const Point2D & to, std::size_t segment_index,
  std::size_t segment_count, const PlanningLane & left_boundary,
  const PlanningLane & right_boundary, const PlanningParameters & parameters)
{
  const float64 dx = to.x - from.x;
  const float64 dy = to.y - from.y;
  const float64 length = std::hypot(dx, dy);
  if (length <= 1.0e-8) {return false;}
  const std::size_t samples = std::max<std::size_t>(
    1U, static_cast<std::size_t>(std::ceil(length / 0.02)));
  for (std::size_t sample = 0U; sample <= samples; ++sample) {
    const float64 local = static_cast<float64>(sample) / static_cast<float64>(samples);
    const float64 path_ratio = (static_cast<float64>(segment_index) + local) /
      static_cast<float64>(segment_count);
    const Point2D centre{from.x + local * dx, from.y + local * dy};
    if (!FootprintFitsAt(
        centre, dx, dy, SamplePathAtRatio(left_boundary.path, path_ratio),
        SamplePathAtRatio(right_boundary.path, path_ratio), parameters))
    {
      return false;
    }
  }
  return true;
}

void ValidatePlanningParameters(const PlanningParameters & parameters)
{
  RequirePositive(parameters.vehicle_half_length_m, "vehicle_half_length_m");
  RequirePositive(parameters.vehicle_half_width_m, "vehicle_half_width_m");
  RequirePositive(parameters.avoidance_activation_x_m, "avoidance_activation_x_m");
  RequirePositive(parameters.obstacle_match_distance_m, "obstacle_match_distance_m");
  if (!IsFinite(parameters.road_edge_margin_m) || parameters.road_edge_margin_m < 0.0 ||
    !IsFinite(parameters.obstacle_clearance_margin_m) ||
    parameters.obstacle_clearance_margin_m < 0.0 ||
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

bool IsTrackPathInsideEnvelope(
  const PlanningLane & lane, const PlanningLane & left_boundary,
  const PlanningLane & right_boundary, const PlanningParameters & parameters)
{
  if (!IsUsableReferenceLane(lane)) {return false;}
  if (!IsUsableReferenceLane(left_boundary) || !IsUsableReferenceLane(right_boundary)) {
    // 이전 bag의 3선/단일선 메시지는 경계가 없을 수 있다. 이 경우 기존 동작을
    // 유지하되, 경계가 있는 새 corridor에서는 아래 footprint 검사를 강제한다.
    return true;
  }
  const std::size_t segment_count = lane.path.size() - 1U;
  for (std::size_t index = 0U; index < segment_count; ++index) {
    if (!SegmentInsideEnvelope(
        lane.path[index], lane.path[index + 1U], index, segment_count,
        left_boundary, right_boundary, parameters))
    {
      return false;
    }
  }
  return true;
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
