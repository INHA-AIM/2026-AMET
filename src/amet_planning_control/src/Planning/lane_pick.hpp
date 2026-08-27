#ifndef AMET_PLANNING_CONTROL__PLANNING__LANE_PICK_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__LANE_PICK_HPP_

#include <vector>

#include "Global/global.hpp"

// 다섯 경로 중 하나를 고르는 것으로 회피를 끝낸다.
//
// 왜 후보 격자를 만들지 않나
// --------------------------
// 이전 플래너는 기준경로 둘레에 11 개의 횡오프셋 후보를 만들고 비용으로 골랐다.
// 그 코드는 실차에서 한 번도 회피하지 않았는데, 이유가 로직이 아니라 입력이었다 —
// require_camera_confirmation 이 켜져 있어 검출기가 없는 동안 /obstacles 가 전부
// 빈 배열이었다(20260826_023842 에서 787 개 메시지 전부). 즉 그 정교함은 값을
// 치르기만 하고 쓰인 적이 없다.
//
// 인지가 이미 한 곡선에서 다섯 경로를 평행 이동으로 내주므로, 후보를 다시 만드는
// 것은 같은 일을 두 번 하는 것이다. 다섯 중에서 고르면 충분하다:
//
//     콘 y   쓸 수 있는 선                선택(|y| 최소)
//     0.00   left, right                 left
//     0.06   line2, left, right          line2
//     0.18   line2, right                line2
//     0.24   centre, line2, right        centre
//
// 콘 안전반경 0.14 m 에 차 반폭 0.0975 m 를 더한 0.2375 m 가 기본 횡거리이고,
// 이탈 판정은 중심선 기준 |lateral| > 0.4125 m 이므로 다섯 경로(최대 |0.36|)는
// 모두 합법이다. 바퀴 하나가 경계선을 밟는 것은 이탈이 아니다.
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
//: 세게 된다. 실제 문턱은 YAML의 vehicle_half_width + clearance_margin이고
//: obstacle.radius는 PathObstacleClearance가 한 번만 뺀다.
//: 이 거리 안의 장애물만 본다. 계획지평이 1.20 m 이고 그 밖의 콘은 다음
//: 프레임에 다시 보인다.
constexpr float64 c_LANE_PICK_HORIZON_M = 1.40;
// Keep the selected cone until its centre is 20 cm behind base_link. This
// prevents an early return to the centre while the vehicle body is still passing it.
constexpr float64 c_LANE_PICK_REAR_HORIZON_M = -0.20;

struct LanePickCandidate
{
  LaneSource source{LaneSource::kNone};
  const PlanningLane * lane{nullptr};
  float64 mean_abs_offset_m{0.0};
  float64 mean_offset_m{0.0};
  float64 obstacle_clearance_m{0.0};
  bool clear{false};
};

struct LanePickResult
{
  bool valid{false};
  LaneSource source{LaneSource::kNone};
  PlanningLane lane;
  std::size_t obstacles_on_road{0};
  std::size_t obstacles_seen{0};
  std::vector<LanePickCandidate> candidates;
};

// 후보가 안전하다고 인정되는 obstacle 원 외곽부터 차량 중심경로까지의 거리.
// obstacle.radius는 PathObstacleClearance에서 이미 빠진다.
[[nodiscard]] float64 RequiredPathClearance(const PlanningParameters & parameters);

// road 격자 안에 중심이 있는 장애물만 남긴다. 격자가 무효면 전부 남긴다 —
// 인지가 죽었을 때 회피를 조용히 끄는 것보다 과하게 피하는 편이 낫다.
[[nodiscard]] std::vector<Obstacle2D> KeepObstaclesOnRoad(
  const std::vector<Obstacle2D> & obstacles, const DrivableGrid & grid);

// 경로에서 장애물 원까지의 최소 여유. 장애물이 없으면 무한대를 뜻하는 큰 값.
[[nodiscard]] float64 PathObstacleClearance(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles);

// 다섯 경로 중 장애물을 비켜가면서 중앙에서 가장 가까운 것.
[[nodiscard]] LanePickResult PickLane(
  const PerceivedLaneGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);

#endif  // AMET_PLANNING_CONTROL__PLANNING__LANE_PICK_HPP_
