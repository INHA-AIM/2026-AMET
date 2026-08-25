#ifndef AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_

#include "Global/global.hpp"

void ValidatePlanningParameters(const PlanningParameters & parameters);  // 플래닝 YAML 파라미터를 검증한다.
[[nodiscard]] bool ShouldRunLocalPlanner(
  const std::vector<Point2D> & reference_path,
  const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);  // 미래 기준 경로와 겹치는 장애물만 로컬 플래너를 활성화한다.
[[nodiscard]] std::vector<Point2D> SampleReferencePath(
  const std::vector<Point2D> & reference_path,
  const PlanningParameters & parameters);  // 중심선을 일정 간격으로 재샘플링한다.
[[nodiscard]] std::vector<Point2D> CalculateCandidatePath(
  const std::vector<Point2D> & sampled_reference,
  float64 lateral_offset_m);  // 중심선에서 횡오프셋 후보 하나를 생성한다.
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
  std::size_t & x_index, std::size_t & y_index);  // base_link 좌표를 격자 좌표로 변환한다.
[[nodiscard]] std::size_t CountNonDrivablePathPoints(
  const std::vector<Point2D> & path, const DrivableGrid & grid);  // 주행 불가능 격자의 경로점 수를 센다.
[[nodiscard]] float64 CalculateDrivableAreaCost(
  const std::vector<Point2D> & path, const DrivableGrid & grid,
  const PlanningParameters & parameters);  // 주행 불가능 경로점 비율을 비용으로 변환한다.
[[nodiscard]] float64 CalculatePathCost(
  const std::vector<Point2D> & path, float64 lateral_offset_m, float64 drivable_area_cost,
  float64 obstacle_collision_cost,
  const PlanningParameters & parameters);  // 경로의 전체 비용을 계산한다.
[[nodiscard]] bool IsCandidateSwitchWorthwhile(
  float64 current_cost,
  float64 proposed_cost,
  float64 cost_margin);  // 새 후보가 임계값보다 확실히 저렴한지 판단한다.
[[nodiscard]] PlanningResult PlanLocalPath(
  const PlanningLane & reference_lane, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);  // 후보를 생성·평가하고 최종 경로를 선택한다.

[[nodiscard]] PlanningResult PlanLocalPathWithPreviewCosts(
  const PlanningLane & reference_lane, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters,
  const std::vector<float64> & preview_collision_costs);  // 긴 1단 후보의 방향별 충돌 비용을 짧은 2단 후보에 반영한다.

#endif  // AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_
