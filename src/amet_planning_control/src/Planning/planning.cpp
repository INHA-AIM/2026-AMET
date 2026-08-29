#include "Planning/planning.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

using namespace std;

namespace
{
constexpr float64 kEnvelopeToleranceM = 1.0e-6;

}  // namespace

// ==================== 플래닝 파라미터 검증 ====================
void RequirePositive(float64 value, const char * name)
{
  if (!IsFinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be finite and positive");
  }
}

struct RoadCrossSection
{
  bool valid{false};
  Point2D left;
  Point2D right;
};

RoadCrossSection ProjectRoadCrossSection(
  const Point2D & point, const PlanningLane & left_boundary,
  const PlanningLane & right_boundary)
{
  RoadCrossSection result;
  if (left_boundary.path.size() != right_boundary.path.size() ||
    left_boundary.path.size() < 2U)
  {
    return result;
  }

  float64 nearest_squared = std::numeric_limits<float64>::infinity();
  std::size_t nearest_segment = 0U;
  float64 nearest_ratio = 0.0;
  const std::size_t last_segment = left_boundary.path.size() - 2U;
  for (std::size_t index = 0U; index <= last_segment; ++index) {
    const Point2D centre_from{
      0.5 * (left_boundary.path[index].x + right_boundary.path[index].x),
      0.5 * (left_boundary.path[index].y + right_boundary.path[index].y)};
    const Point2D centre_to{
      0.5 * (left_boundary.path[index + 1U].x + right_boundary.path[index + 1U].x),
      0.5 * (left_boundary.path[index + 1U].y + right_boundary.path[index + 1U].y)};
    const float64 dx = centre_to.x - centre_from.x;
    const float64 dy = centre_to.y - centre_from.y;
    const float64 length_squared = dx * dx + dy * dy;
    if (length_squared <= 1.0e-12) {continue;}
    const float64 raw_ratio =
      ((point.x - centre_from.x) * dx + (point.y - centre_from.y) * dy) /
      length_squared;
    const float64 clamped_ratio = std::clamp(raw_ratio, 0.0, 1.0);
    const float64 projected_x = centre_from.x + clamped_ratio * dx;
    const float64 projected_y = centre_from.y + clamped_ratio * dy;
    const float64 distance_squared =
      (point.x - projected_x) * (point.x - projected_x) +
      (point.y - projected_y) * (point.y - projected_y);
    if (distance_squared >= nearest_squared) {continue;}
    nearest_squared = distance_squared;
    nearest_segment = index;
    // 차량 원점은 첫 0.20 m 단면보다 뒤에 있다. 첫/마지막 segment만 선형
    // 외삽해 근거리도 같은 도로 폭과 방향으로 검사한다.
    nearest_ratio = ((index == 0U && raw_ratio < 0.0) ||
      (index == last_segment && raw_ratio > 1.0)) ? raw_ratio : clamped_ratio;
  }
  if (!IsFinite(nearest_squared)) {return result;}

  const auto interpolate = [&](const PlanningLane & boundary) {
      const Point2D & from = boundary.path[nearest_segment];
      const Point2D & to = boundary.path[nearest_segment + 1U];
      return Point2D{from.x + nearest_ratio * (to.x - from.x),
        from.y + nearest_ratio * (to.y - from.y)};
    };
  result.left = interpolate(left_boundary);
  result.right = interpolate(right_boundary);
  result.valid = true;
  return result;
}

bool FootprintOverlapsAt(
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
  const float64 body_extent =
    parameters.vehicle_half_length_m * std::abs(tx * nx + ty * ny) +
    parameters.vehicle_half_width_m * std::abs(-ty * nx + tx * ny);
  // 도로 횡단면 [0,width]와 차체 횡단면 [d-e,d+e]의 실제 겹침 길이.
  // 차체 전체를 가두지 않고 트랙에서 완전히 떨어질 때만 hard reject한다.
  const float64 overlap = std::max(0.0,
    std::min(road_width, centre_from_right + body_extent) -
    std::max(0.0, centre_from_right - body_extent));
  return overlap + kEnvelopeToleranceM >= parameters.minimum_track_overlap_m;
}

bool SegmentInsideEnvelope(
  const Point2D & from, const Point2D & to, const PlanningLane & left_boundary,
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
    const Point2D centre{from.x + local * dx, from.y + local * dy};
    const RoadCrossSection cross_section = ProjectRoadCrossSection(
      centre, left_boundary, right_boundary);
    if (!cross_section.valid || !FootprintOverlapsAt(
        centre, dx, dy, cross_section.left, cross_section.right, parameters))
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
    !IsFinite(parameters.minimum_track_overlap_m) ||
    parameters.minimum_track_overlap_m < 0.0 ||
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
  if (left_boundary.path.size() != right_boundary.path.size()) {return false;}
  for (std::size_t index = 0U; index + 1U < lane.path.size(); ++index) {
    if (!SegmentInsideEnvelope(
        lane.path[index], lane.path[index + 1U], left_boundary, right_boundary, parameters))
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
