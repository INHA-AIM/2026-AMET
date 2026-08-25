#ifndef AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_

#include "Global/global.hpp"

void ValidatePlanningParameters(const PlanningParameters & parameters);  // 플래닝 YAML 파라미터를 검증한다.
[[nodiscard]] bool IsUsableReferenceLane(const PlanningLane & lane);  // 경로점과 메타데이터의 기본 추종 조건을 검사한다.
[[nodiscard]] bool IsReferenceInsideWhiteBoundaries(
  const PlanningLane & lane, const PlanningLane & left_boundary,
  const PlanningLane & right_boundary);  // 겹치는 관측 구간에서 차량 중심 경로가 흰 경계 안인지 검사한다.
[[nodiscard]] ReferenceLaneSelection SelectReferenceLane(
  const PerceivedLaneGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);  // Yellow 우선으로 안전한 기준 경로 하나를 선택한다.
[[nodiscard]] PlanningLane SmoothReferenceLane(
  const PlanningLane & reference_lane, const PerceivedLaneGeometry & lanes,
  const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);  // 경계와 주행가능영역 안에서 기준 경로의 꺾임을 완화한다.
[[nodiscard]] std::vector<Point2D> SampleReferencePath(
  const std::vector<Point2D> & reference_path, const PlanningParameters & parameters);  // 중심선을 일정 간격으로 재샘플링한다.
[[nodiscard]] ObstaclePathRelation ProjectObstacleToPath(
  const Obstacle2D & obstacle, const std::vector<Point2D> & reference_path);
[[nodiscard]] bool IsCandidateWithinWhiteBoundaries(
  const std::vector<Point2D> & path, const PlanningLane & left_boundary,
  const PlanningLane & right_boundary, float64 allowed_overrun_m);
[[nodiscard]] std::vector<Point2D> CalculateCandidatePath(
  const std::vector<Point2D> & sampled_reference, float64 lateral_offset_m);
[[nodiscard]] std::vector<Point2D> CalculateCandidatePath(
  const std::vector<Point2D> & sampled_reference, float64 lateral_offset_m,
  float64 lateral_shift_length_m);  // 중심선에서 횡오프셋 후보 하나를 생성한다.
[[nodiscard]] std::vector<Point2D> CalculateEgoAnchoredCandidatePath(
  const std::vector<Point2D> & sampled_reference, float64 lateral_offset_m,
  float64 transition_length_m, float64 planning_horizon_m,
  float64 sample_spacing_m);  // 차량 pose에서 시작해 횡오프셋 경로로 연속 연결한다.
[[nodiscard]] bool IsPathCollision(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);  // 후보 경로와 장애물의 충돌 여부를 검사한다.
[[nodiscard]] std::size_t CountCollidingPathPoints(
  const std::vector<Point2D> & path,
  const std::vector<Obstacle2D> & obstacles);  // 장애물과 충돌하는 고유 경로점 수를 센다.
[[nodiscard]] float64 CalculateObstacleCollisionCost(
  std::size_t collision_count, std::size_t path_point_count,
  const PlanningParameters & parameters);  // 충돌 경로점 비율을 장애물 비용으로 변환한다.
[[nodiscard]] bool IsDrivableGridValid(const DrivableGrid & grid);  // 주행가능영역 격자 메타데이터를 검사한다.
[[nodiscard]] bool WorldToDrivableGrid(
  const Point2D & point, const DrivableGrid & grid,
  std::size_t & x_index, std::size_t & y_index);  // base_link 좌표를 주행가능영역 격자 좌표로 변환한다.
[[nodiscard]] std::size_t CountNonDrivablePathPoints(
  const std::vector<Point2D> & path, const DrivableGrid & grid);  // 주행불가능 격자에 놓인 경로점 수를 센다.
[[nodiscard]] float64 CalculateDrivableAreaCost(
  const std::vector<Point2D> & path, const DrivableGrid & grid,
  const PlanningParameters & parameters);  // 주행불가능 경로점 비율을 비용으로 변환한다.
[[nodiscard]] float64 CalculatePathCost(
  const std::vector<Point2D> & path, float64 lateral_offset_m, float64 drivable_area_cost,
  float64 obstacle_collision_cost,
  const PlanningParameters & parameters);  // 경로의 전체 비용을 계산한다.
[[nodiscard]] PlanningResult PlanLocalPath(
  const PlanningLane & reference_lane, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);
[[nodiscard]] PlanningResult PlanLocalPath(
  const PlanningLane & reference_lane, const PerceivedLaneGeometry & lanes,
  const std::vector<Obstacle2D> & obstacles, const PlanningParameters & parameters);  // 후보를 생성·평가해 최종 경로를 선택한다.
[[nodiscard]] PlanningResult PlanLocalPathWithPreviewCosts(
  const PlanningLane & reference_lane, const PerceivedLaneGeometry & lanes,
  const std::vector<Obstacle2D> & obstacles, const PlanningParameters & parameters,
  const std::vector<float64> & preview_collision_costs,
  int preferred_avoidance_direction);  // 장거리 프리뷰 비용과 유지된 회피 방향을 반영해 경로를 선택한다.

#endif  // AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_
