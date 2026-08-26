#ifndef AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_

#include "Global/global.hpp"

void ValidatePlanningParameters(const PlanningParameters & parameters);  // 플래닝 YAML 파라미터를 검증한다.
[[nodiscard]] bool IsUsableReferenceLane(const PlanningLane & lane);  // 경로점과 메타데이터의 기본 추종 조건을 검사한다.
[[nodiscard]] bool IsReferenceInsideWhiteBoundaries(
  const PlanningLane & lane, const PlanningLane & left_boundary,
  const PlanningLane & right_boundary);  // 겹치는 관측 구간에서 차량 중심 경로가 흰 경계 안인지 검사한다.
[[nodiscard]] bool IsDrivableGridValid(const DrivableGrid & grid);  // 주행가능영역 격자 메타데이터를 검사한다.
[[nodiscard]] bool WorldToDrivableGrid(
  const Point2D & point, const DrivableGrid & grid,
  std::size_t & x_index, std::size_t & y_index);  // base_link 좌표를 격자 좌표로 변환한다.
[[nodiscard]] float64 MeanAbsoluteLateralOffset(
  const std::vector<Point2D> & path);  // 경로의 평균 |횡오프셋|. 중앙에 가까운 경로를 고르는 데 쓴다.

#endif  // AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_
