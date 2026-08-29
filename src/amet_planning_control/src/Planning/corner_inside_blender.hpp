#ifndef AMET_PLANNING_CONTROL__PLANNING__CORNER_INSIDE_BLENDER_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__CORNER_INSIDE_BLENDER_HPP_

#include <vector>

#include "Global/global.hpp"
#include "Planning/lane_pick.hpp"
#include "Planning/path_conditioner.hpp"

struct CornerInsideBlendParameters
{
  bool enable{true};
  // 1.0이어도 코너 안쪽 차로 중심까지만 이동한다.
  float64 maximum_inside_ratio{1.0};
  float64 curvature_threshold_m_inv{0.45};
  float64 transition_distance_m{0.25};
};

struct CornerInsideBlendReport
{
  bool requested{false};
  bool applied{false};
  int turn_sign{0};  // +1=left, -1=right
  float64 peak_blend_ratio{0.0};
  PathConditionStatus condition_status{PathConditionStatus::kInvalidInput};
};

void ValidateCornerInsideBlendParameters(
  const CornerInsideBlendParameters & parameters);

// 장애물 회피가 없고 중앙 경로를 선택했을 때만 중앙->코너 안쪽 차로 중심을
// 공간 smoothstep으로 블렌딩한다. 결과는 다시 차량 원점 cubic conditioning,
// 곡률/envelope/직사각형 swept 충돌검사를 통과해야 채택된다.
[[nodiscard]] PlanningLane BlendCornerInsidePath(
  const PerceivedTrackGeometry & lanes, const PlanningLane & selected,
  TrackPathRole selected_role, bool avoidance_active,
  const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & planning_parameters,
  const PathConditionerParameters & path_conditioner_parameters,
  const CornerInsideBlendParameters & parameters,
  CornerInsideBlendReport & report);

#endif  // AMET_PLANNING_CONTROL__PLANNING__CORNER_INSIDE_BLENDER_HPP_
