#ifndef AMET_PLANNING_CONTROL__PLANNING__LANE_PICK_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__LANE_PICK_HPP_

#include <vector>

#include "Global/global.hpp"

struct PathConditionerParameters;

// 인지가 제공한 세 주행 중심 경로 중 하나를 고른다. 좌우 외곽 경계는 직접
// 추종하지 않고 차량 footprint가 머물 수 있는 envelope와, 안전 경로가 전혀
// 없을 때의 emergency limit 생성에만 사용한다.
//
// 왜 후보 격자를 만들지 않나
// --------------------------
// 이전 플래너는 기준경로 둘레에 11 개의 횡오프셋 후보를 만들고 비용으로 골랐다.
// 그 코드는 실차에서 한 번도 회피하지 않았는데, 이유가 로직이 아니라 입력이었다 —
// require_camera_confirmation 이 켜져 있어 검출기가 없는 동안 /obstacles 가 전부
// 빈 배열이었다(20260826_023842 에서 787 개 메시지 전부). 즉 그 정교함은 값을
// 치르기만 하고 쓰인 적이 없다.
//
// 인지가 이미 같은 corridor에서 track_center와 좌우 차로 중심을 내주므로 후보를
// 11개로 다시 생성하지 않는다. 정상 후보는 세 중심선뿐이며 외곽 경계 자체를
// 차량 중심 경로로 사용하지 않는다.
//
// 장애물은 road 마스크로 거른다
// -----------------------------
// 라이다 점을 BEV 로 옮겨 주행가능 격자 안에 드는 것만 남기면, 벽·관중·부스가
// 클러스터링 이전에 사라진다. 콘 지름이나 클러스터 점수 같은 휴리스틱을 조율할
// 필요가 없어진다 — road 위에 있으면 무엇이든 장애물이고, 밖이면 무엇이든
// 아니다. 720 빔 전부를 투영하고 격자를 조회하는 데 0.021 ms 다.

//: 필요한 여유. **차 반폭 + 여유 마진**이지 콘 반경을 포함하지 않는다 —
//: PathObstacleClearance 가 이미 장애물 반경을 빼고 돌려주기 때문이다. 처음에
//: 0.2375(=콘 안전반경 0.14 + 차 반폭 0.0975)를 넣으면 반경을 두 번
//: 세게 된다. 실제 문턱은 YAML의 vehicle_half_width +
//: obstacle_clearance_margin이고
//: obstacle.radius는 PathObstacleClearance가 한 번만 뺀다.
//: 이 거리 안의 장애물만 본다. 계획지평이 1.20 m 이고 그 밖의 콘은 다음
//: 프레임에 다시 보인다.
constexpr float64 c_LANE_PICK_HORIZON_M = 1.40;
// Keep the selected cone until its centre is 20 cm behind base_link. This
// prevents an early return to the centre while the vehicle body is still passing it.
constexpr float64 c_LANE_PICK_REAR_HORIZON_M = -0.20;

struct TrackPathCandidate
{
  TrackPathRole role{TrackPathRole::kNone};
  PlanningLane lane;
  float64 mean_abs_offset_m{0.0};
  float64 mean_offset_m{0.0};
  float64 obstacle_clearance_m{0.0};
  bool inside_road_envelope{false};
  bool clear{false};
};

struct TrackPathPickResult
{
  bool valid{false};
  TrackPathRole role{TrackPathRole::kNone};
  PlanningLane lane;
  std::size_t obstacles_on_road{0};
  std::size_t obstacles_seen{0};
  std::vector<TrackPathCandidate> candidates;
};

// 후보가 안전하다고 인정되는 obstacle 원 외곽부터 차량 중심경로까지의 거리.
// obstacle.radius는 PathObstacleClearance에서 이미 빠진다.
[[nodiscard]] float64 RequiredPathClearance(const PlanningParameters & parameters);

// 다섯 경로의 외곽 경계로 도로 위 장애물을 우선 판정한다. 시맨틱 모델은
// 콘 중심을 정확히 non-drivable로 분할하므로 grid 한 셀만 보면 잘 검출한
// 콘을 도로 밖으로 버리게 된다. 경계를 쓸 수 없거나 종방향 범위 밖이면
// 장애물 원 주변의 grid를 보조로 쓴다. 모르는 경우는 보수적으로 남긴다.
[[nodiscard]] std::vector<Obstacle2D> KeepObstaclesOnRoad(
  const std::vector<Obstacle2D> & obstacles, const PerceivedTrackGeometry & lanes);

// 회피 latch가 활성인 동안에는 카메라 도로 판정이 순간적으로 끊겨도 복귀
// 경로가 LiDAR 물체를 가로지르면 안 된다. 도로 여부를 묻지 않고 현재 계획
// 지평 안의 유효한 LiDAR 장애물을 남긴다. 평상시 회피 시작 판정에는 쓰지 않는다.
[[nodiscard]] std::vector<Obstacle2D> KeepNearbyLidarObstaclesForActiveAvoidance(
  const std::vector<Obstacle2D> & obstacles);

// 경로에서 장애물 원까지의 최소 여유. 장애물이 없으면 무한대를 뜻하는 큰 값.
[[nodiscard]] float64 PathObstacleClearance(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles);

// 다섯 경로 중 장애물을 비켜가면서 중앙에서 가장 가까운 것.
[[nodiscard]] TrackPathPickResult PickTrackPath(
  const PerceivedTrackGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);

// Runtime overload: emergency-limit candidates use the same vehicle-anchored,
// curvature-limited point contract as the three ordinary lane centres.
[[nodiscard]] TrackPathPickResult PickTrackPath(
  const PerceivedTrackGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters,
  const PathConditionerParameters & path_conditioner_parameters);

#endif  // AMET_PLANNING_CONTROL__PLANNING__LANE_PICK_HPP_
