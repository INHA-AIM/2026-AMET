#ifndef AMET_PLANNING_CONTROL__PLANNING__CORRIDOR_GUARD_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__CORRIDOR_GUARD_HPP_

#include "Global/global.hpp"

// 인지가 낸 코리도를 제어에 넘기기 전에 거르고 메운다.
//
// 왜 필요한가 — 08-26 bag(유효 코리도 2347 프레임) 실측
// ----------------------------------------------------
// 코너에서 차로 경계가 안 잡히고 노란 점선만 남으면 코리도가 거의 직각으로
// 꺾여 나온다. 그런데 그것은 급한 코너가 아니라 **인지 오류**다:
//
//   코리도 방위각   시사한 회전    이후 1 초간 실제 회전
//   20~45 deg       40~ 90 deg    36.5 deg
//   45~60 deg       90~120 deg    45.2 deg
//   60~90 deg      120~180 deg    33.0 deg   <- 덜 돌았다
//
// 직각급 24 프레임이 시사한 회전은 120~180 deg 인데 실제로는 33 deg 만 돌았고,
// 이는 45~60 deg 그룹(45.2)보다도 작다. 원호로 환산한 곡률 2|b|/호길이 가
// 차의 최대 곡률 2.022 1/m(최소 회전반경 0.4945 m)를 넘는 프레임이 전체의
// 7.8%, 45~60 deg 의 70%, 60~90 deg 의 100% 다 — 애초에 실현할 수 없는 지시다.
//
// 그리고 그 프레임들은 튄다. 방위각의 프레임 간 변화 p95 는 양쪽 경계가 잡힐
// 때 14.9 deg, 한쪽 이하일 때 33.8 deg 이고 최대 118 deg 다. 자차가 한 프레임
// (15 Hz)에 돌 수 있는 각도는 v*kmax/15 = 3.3 deg 이므로 30 deg 넘는 변화는
// 정의상 관측 오류다.
//
// 시간 융합은 지평을 늘리지 못한다
// -------------------------------
// 과거 코리도를 현재 프레임으로 옮기면 자차가 전진한 만큼 **가까워진다.**
// 1 초 전 끝점(중앙 0.95 m)은 지금 0.46 m 뒤다. 그러니 이 메모리는 미리보기를
// 늘리는 장치가 아니라 **튀는 프레임을 메우는 장치**다. 실제로 노리는 것은
// 위의 33.8 deg 점프와 코리도가 통째로 무효인 2.9% 프레임이다.

struct CorridorGuardParameters
{
  //: A. 이 곡률을 넘는 코리도는 버린다(1/m). 0 이면 검사를 끈다.
  //: 기본값은 차의 최대 곡률이다 — 그보다 급한 지시는 따를 수가 없다.
  float64 max_curvature{2.022};

  //: B. 버린 자리를 직전 코리도로 메울 때 그것을 몇 초까지 쓸지.
  //: 0 이면 한 프레임만 쥔다(움직임 보정도 하지 않는다).
  float64 memory_sec{0.5};
};

struct CorridorGuardReport
{
  bool infeasible{false};        // 이번 프레임이 실현 불가능해 버려졌나
  bool filled_from_memory{false};  // 직전 코리도로 메웠나
  float64 curvature{0.0};        // 이번 프레임이 시사한 곡률
  float64 memory_age_sec{0.0};
};

// 경로가 시사하는 곡률. 원호 가정에서 현의 방위각은 회전각의 절반이므로
// kappa = 2*|bearing| / 호길이 다.
[[nodiscard]] float64 ImpliedCurvature(const std::vector<Point2D> & path) noexcept;

// 자차가 dt 동안 v 로 전진하고 yaw_rate 로 돌았을 때, 옛 차량좌표의 점이
// 새 차량좌표에서 어디인가.
[[nodiscard]] Point2D CarryPoint(
  const Point2D & point, float64 speed_mps, float64 yaw_rate_rps, float64 dt_sec) noexcept;

// 좌우 경계 경로 사이의 반폭. 둘 중 하나라도 없으면 0(모름)을 돌려준다 —
// 0.36 을 가정해 버리면 좁은 길에서 감속할 이유가 사라진다.
[[nodiscard]] float64 RoadHalfWidth(const PerceivedLaneGeometry & lanes) noexcept;

class CorridorGuard
{
public:
  CorridorGuardReport Apply(
    PerceivedLaneGeometry & lanes, float64 speed_mps, float64 yaw_rate_rps,
    float64 dt_sec, const CorridorGuardParameters & parameters);
  void Reset() noexcept;

private:
  PerceivedLaneGeometry remembered_;
  bool has_memory_{false};
  float64 memory_age_sec_{0.0};
};

#endif  // AMET_PLANNING_CONTROL__PLANNING__CORRIDOR_GUARD_HPP_
