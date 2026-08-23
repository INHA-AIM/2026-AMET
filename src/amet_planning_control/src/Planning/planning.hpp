#ifndef AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_

#include "Global/global.hpp"

void ValidatePlanningParameters(const PlanningParameters & parameters);  // 플래닝 YAML 값의 유효성을 검사한다.
[[nodiscard]] std::vector<Point2D> SampleReferencePath(
  const std::vector<Point2D> & reference_path, const PlanningParameters & parameters);  // 노란 중심선을 일정 간격으로 재샘플링한다.
[[nodiscard]] std::vector<Point2D> CalculateCandidatePath(
  const std::vector<Point2D> & sampled_reference, float64 lateral_offset_m);  // 중심선에서 횡오프셋된 후보 하나를 생성한다.
[[nodiscard]] bool IsPathCollision(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);  // 후보 경로점과 장애물 원의 충돌 여부를 검사한다.
[[nodiscard]] bool IsDrivableGridValid(const DrivableGrid & grid);  // 주행가능영역 격자 메타데이터와 배열 크기를 검사한다.
[[nodiscard]] bool WorldToDrivableGrid(
  const Point2D & point, const DrivableGrid & grid,
  std::size_t & x_index, std::size_t & y_index);  // base_link 좌표를 주행가능영역 격자 좌표로 변환한다.
[[nodiscard]] std::size_t CountNonDrivablePathPoints(
  const std::vector<Point2D> & path, const DrivableGrid & grid);  // 주행불가능 셀 또는 격자 밖에 놓인 경로점 수를 센다.
[[nodiscard]] float64 CalculateDrivableAreaCost(
  const std::vector<Point2D> & path, const DrivableGrid & grid,
  const PlanningParameters & parameters);  // 주행불가능 경로점 비율을 가중 비용으로 변환한다.
[[nodiscard]] float64 CalculatePathCost(
  const std::vector<Point2D> & path, float64 lateral_offset_m, float64 drivable_area_cost,
  const PlanningParameters & parameters);  // 중심선 이탈·방향 변화·주행영역 비용을 합산한다.
[[nodiscard]] PlanningResult PlanLocalPath(
  const PlanningLane & reference_lane, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);  // 후보 생성·검사·비용 비교 후 최종 경로를 선택한다.

#endif  // AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_
