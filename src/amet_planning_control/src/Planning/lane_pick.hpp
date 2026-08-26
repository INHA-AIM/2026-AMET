#ifndef AMET_PLANNING_CONTROL__PLANNING__LANE_PICK_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__LANE_PICK_HPP_

#include <vector>

#include "Global/global.hpp"

// 다섯 경로 중 하나를 고르는 것으로 회피를 끝낸다.
//
// 왜 후보 격자를 만들지 않나
// --------------------------
// 이전 플래너는 기준경로 둘레에 횡오프셋 후보를 만들고 흰 경계 포함검사(x에서
// y를 찾는 PathYAtX)로 골랐다. 그 검사는 경로가 90도에 가깝게 꺾이면(x가 더
// 이상 단조가 아니면) 엉뚱한 세그먼트끼리 비교돼 곡선에서 후보가 통째로
// 떨어지고 판제가 멈췄다.
//
// 인지가 이미 한 곡선에서 다섯 경로를 평행 이동으로 내주므로, 후보를 다시 만드는
// 것은 같은 일을 두 번 하는 것이다. 다섯 중에서 고르면 충분하고, 안전성도
// 경계 포함검사가 아니라 경로-장애물 거리(PathObstacleClearance, point-to-segment)
// 로만 판단하므로 경로가 얼마나 휘든 깨지지 않는다:
//
//     콘 y   쓸 수 있는 선                선택(|y| 최소)
//     0.00   left, right                 left
//     0.06   line2, left, right          line2
//     0.18   line2, right                line2
//     0.24   centre, line2, right        centre
//
// 콘 안전반경 0.13 m 에 차 반폭 0.0975 m 를 더한 0.2275 m 가 필요 횡거리이고,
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
//: 0.2275(=콘 안전반경 0.13 + 차 반폭 0.0975)를 넣었는데, 그러면 반경을 두 번
//: 세어 콘 중심에서 0.3575 m 를 요구하게 된다. 도로 반폭이 0.36 m 이므로 그
//: 조건은 사실상 아무 선도 만족하지 못하고, 회피가 늘 바깥 경계로 튄다.
constexpr float64 c_LANE_PICK_CLEARANCE_M = 0.1275;   // 0.0975 + 3 cm

//: 이미 회피 중일 때 요구하는 여유. 문턱을 넘나드는 값에서 왕복하지 않도록
//: 벗어날 때보다 크게 잡는다. 실차에서 첫 콘을 스친 것은 문턱을 겨우 넘는
//: 선을 골랐기 때문이다 — 확실히 비켜가는 선을 고르게 여유를 더 준다.
constexpr float64 c_LANE_PICK_AVOID_MARGIN_M = 0.06;

//: 장애물을 이 거리 안에서 보면 **미리** 선을 옮긴다. 콘이 인식되는 시점은
//: 늦지 않았다(영상 확인) — 늦은 것은 반응이다. 라이다는 3 m 까지 정확하지만
//: road 마스크는 1.5 m 밖에서 10 cm 가 1.6 픽셀이라 못 믿는다. 그래서 판정
//: 거리는 늘리되 마스크 필터는 가까운 곳에만 건다(c_LANE_PICK_MASK_TRUST_M).
constexpr float64 c_LANE_PICK_HORIZON_M = 1.80;
constexpr float64 c_LANE_PICK_MASK_TRUST_M = 1.20;

//: 한 칸(0.18 m)을 20 deg 조향으로 실제로 옮겨가는 데 필요한 거리.
//: hold_sec = 이 값 / 속도. 그보다 짧게 잡으면 다 옮기기 전에 지시가 바뀐다.
//: v=0.30 -> 1.75 s, v=0.60 -> 0.88 s.
constexpr float64 c_LANE_PICK_STEP_TRAVEL_M = 0.526;
constexpr float64 c_LANE_PICK_HOLD_MIN_SEC = 0.30;
constexpr float64 c_LANE_PICK_HOLD_MAX_SEC = 2.00;

//: 코너의 세기는 **코리도 끝점의 방위각**으로 잰다. 처음에 곡률(heading 차를
//: 호길이로 나눈 값)을 썼는데 실제 조향과의 상관이 +0.135 밖에 안 됐다 —
//: 경로점 간격이 0.10 m 이고 BEV 끝에서 그 간격이 한두 픽셀이라 국소 heading
//: 차가 대부분 잡음이다. 끝점 방위각은 같은 bag 에서 다음 1 초의 실제 yaw
//: rate 와 상관 +0.817 이었다(끝점 y 는 +0.831 로 사실상 같은 값이다).
//:
//:   |방위각| > 20 deg 인 프레임 28.4%, 그때 실제 |yaw rate| 중앙값 0.68 rad/s
//:                     나머지 71.6%,                          0.09 rad/s
//:
//: 20 deg 를 넘으면 안쪽으로 한 칸, 두 배를 넘으면 두 칸(p90 = 40.2 deg).
constexpr float64 c_LANE_PICK_CORNER_DEG = 20.0;

struct LanePickCandidate
{
  LaneSource source{LaneSource::kNone};
  const PlanningLane * lane{nullptr};
  float64 mean_abs_offset_m{0.0};
  float64 obstacle_clearance_m{0.0};
  bool clear{false};          // 최소 여유를 넘는가
  bool clear_with_margin{false};   // 확실히 비켜가는가
  int step{0};                // 중앙에서 몇 칸인가 (오른쪽 음수)
};

// 다섯 경로의 사다리. 오른쪽이 음수다:
//     right -2, line2 -1, yellow/center 0, line1 +1, left +2
// 전환은 **한 칸씩**만 한다 — 두 칸을 한 번에 뛰면 기준이 0.36 m 점프하고
// Stanley 의 cross-track 항만으로 조향이 포화한다. 옆 칸을 경유하면 같은
// 목적지에 가면서 조향이 두 번에 나뉜다(아웃-인).
[[nodiscard]] int LaneStep(LaneSource source) noexcept;

// 한 칸을 점유해야 하는 시간. 속도에 반비례한다 — 한 칸(0.18 m)을 실제로
// 옮겨가는 데 걸리는 시간보다 짧으면 다 옮기기 전에 지시가 바뀐다.
[[nodiscard]] float64 LaneHoldSeconds(float64 speed_mps, float64 scale = 1.0) noexcept;

// 프레임 사이에 남는 것. 지금 어느 칸에 있고 얼마나 있었는지.
struct LanePickMemory
{
  LaneSource held{LaneSource::kNone};
  float64 held_for_sec{0.0};
};

struct LanePickResult
{
  bool valid{false};
  LaneSource source{LaneSource::kNone};   // 실제로 따라가는 칸(경유 중일 수 있다)
  LaneSource desired{LaneSource::kNone};  // 목적지 칸
  PlanningLane lane;
  std::size_t obstacles_on_road{0};
  std::size_t obstacles_seen{0};
  float64 corner_deg{0.0};   // 코리도 끝점 방위각. 왼쪽으로 굽으면 양수
  float64 corner_distance_m{-1.0};   // 코너까지 경로거리. 음수면 코너 없음
  int target_step{0};
  bool holding{false};        // 점유 시간을 채우느라 아직 못 옮기는 중
  std::vector<LanePickCandidate> candidates;
};

// road 격자 안에 중심이 있는 장애물만 남긴다. 격자가 무효면 전부 남긴다 —
// 인지가 죽었을 때 회피를 조용히 끄는 것보다 과하게 피하는 편이 낫다.
[[nodiscard]] std::vector<Obstacle2D> KeepObstaclesOnRoad(
  const std::vector<Obstacle2D> & obstacles, const DrivableGrid & grid);

// 경로에서 장애물 원까지의 최소 여유. 장애물이 없으면 무한대를 뜻하는 큰 값.
[[nodiscard]] float64 PathObstacleClearance(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles);

// 코리도 끝점의 방위각(도). 왼쪽으로 굽으면 양수. 코너 안쪽이 어느 쪽인지
// 말해 준다.
[[nodiscard]] float64 CorridorTurnDegrees(const std::vector<Point2D> & path) noexcept;

// 평시에 노리는 칸. 직선에서는 0(중앙), 코너에서는 안쪽으로 한두 칸.
// threshold_deg 가 0 이하면 편향을 끈다.
[[nodiscard]] int CornerTargetStep(float64 turn_deg, float64 threshold_deg) noexcept;

// 코너까지의 **경로 거리**(호길이). 시작점에서 각 점까지 그은 현의 방위각이
// 처음으로 threshold_deg 를 넘는 지점까지의 거리다. 끝까지 넘지 않으면 음수를
// 돌려주고, 그것이 "이 프레임에는 코너가 없다"는 뜻이다.
//
// 왜 인지가 아니라 여기서 내나
// ----------------------------
// road_sem 코리도 경로(corridor_to_five_lines)는 LaneResult.has_corner 를
// **False 로 하드코딩**해서 내려보낸다. 코너 검출은 구 HSV 파이프라인
// (opencv/bev.py)에만 있고 지금 쓰는 경로에는 연결되어 있지 않다. 그래서
// corner_speed_mps / corner_lookahead_m 가 한 번도 걸리지 않았고, 차는 90도
// 코너를 순항 속도 그대로 진입해 바깥으로 밀렸다(2026-08-26 시뮬 실측).
//
// 코리도 방위각은 이미 실측으로 검증된 지표다 — 다음 1 초의 실제 yaw rate 와
// 상관 +0.817. 같은 곡선에서 거리까지 함께 내면 인지 메시지 계약을 바꾸지 않고
// 모든 차선 소스(yellow/white)에 같은 판정을 줄 수 있다.
//
// 방위각을 재기 전에 현이 0.2 m 는 되어야 한다. CorridorTurnDegrees 와 같은
// 이유다 — 경로점 간격이 0.10 m 라 짧은 현의 방위각은 대부분 잡음이다.
[[nodiscard]] float64 CorridorCornerDistance(
  const std::vector<Point2D> & path, float64 threshold_deg) noexcept;

// 다섯 경로 중 장애물을 비켜가면서 목표 칸에 가장 가까운 것.
// memory/dt_sec 를 주면 한 칸씩 경유하는 전환과 점유 시간이 적용된다.
[[nodiscard]] LanePickResult PickLane(
  const PerceivedLaneGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters, LanePickMemory * memory = nullptr,
  float64 dt_sec = 0.0, float64 speed_mps = 0.30);

#endif  // AMET_PLANNING_CONTROL__PLANNING__LANE_PICK_HPP_
