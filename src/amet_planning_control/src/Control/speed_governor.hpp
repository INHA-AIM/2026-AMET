#ifndef AMET_PLANNING_CONTROL__CONTROL__SPEED_GOVERNOR_HPP_
#define AMET_PLANNING_CONTROL__CONTROL__SPEED_GOVERNOR_HPP_

#include "Global/global.hpp"

// 속도를 무엇으로 줄이고 어디서 다시 올릴지.
//
// 왜 곡률 하나로는 부족한가
// -------------------------
// 예전 규칙은 **이미 내보낸 조향**에서 곡률을 얻어 감속했다. 그것은 예측이
// 아니라 반응이라, 코너에 들어가고 나서야 느려진다. 게다가 min 하나로 자르니
// 문턱을 넘나드는 곳에서 속도가 계단처럼 튄다.
//
// 여기서는 네 가지를 각각 상한으로 만들고 **소프트민**으로 섞는다. 소프트민은
// 가장 작은 상한을 따르되 다른 상한이 가까이 있으면 조금 더 낮춰 주므로,
// 상한들이 교차하는 지점에서 명령이 꺾이지 않는다.
//
//   1. 곡률    코리도가 시사하는 곡률과 지금 조향의 곡률 중 큰 쪽으로
//              v <= sqrt(a_lat / kappa). 코리도 쪽이 코너를 먼저 안다.
//   2. 가시거리 코리도가 닿는 거리를 preview_time 으로 나눈다. 08-26 bag 에서
//              끝점은 직선 0.95 m, 급코너 0.60 m 였다 — 안 보이면 늦춘다.
//   3. 도로폭   주행가능 폭이 좁으면 늦춘다. 폭은 코리도의 좌우 여유에서 온다.
//   4. 장애물   가장 가까운 콘까지의 거리로 선형 감속.
//
// 마지막에 최소·최대로 자르고, 기존 가감속 제한이 부드럽게 만든다.
//
// 쉬운 곳에서는 순항보다 빠르게
// -----------------------------
// 네 상한이 모두 넉넉하면 cruise 가 아니라 maximum_speed 까지 올라간다. 랩타임은
// 어려운 곳에서 버는 게 아니라 쉬운 곳에서 번다. cruise 는 "보통 이 정도"이고
// maximum 이 "여기서는 여기까지"다.

struct SpeedGovernorParameters
{
  //: 0 이면 조절기를 끄고 예전 규칙(조향 곡률 + corner flag)만 쓴다.
  bool enable{true};
  //: 코리도가 닿는 거리를 몇 초 앞을 보는 것으로 칠지. 이 시간 안에 설 수
  //: 있어야 한다는 뜻이 아니라, 보이는 만큼만 달린다는 뜻이다.
  float64 preview_time_sec{2.0};
  //: 이 폭(반폭)이면 온전한 속도. 좁아지면 비례해서 준다.
  float64 nominal_road_half_width_m{0.36};
  float64 minimum_road_half_width_m{0.22};
  //: 이 거리 밖의 장애물은 속도에 영향을 주지 않는다.
  float64 obstacle_slow_distance_m{0.80};
  //: 소프트민의 부드러움(m/s). 크면 더 뭉근하게 섞이고 전체적으로 조금 느려진다.
  float64 blend_softness_mps{0.10};
};

// 조절기에 주는 이번 프레임의 상황.
struct SpeedGovernorInput
{
  float64 corridor_curvature{0.0};     // 1/m, 부호 없음
  float64 steering_curvature{0.0};     // 1/m, 부호 없음
  float64 corridor_reach_m{0.0};       // 코리도가 닿는 x
  float64 road_half_width_m{0.0};      // 0 이면 모름(폭 제한을 걸지 않는다)
  float64 obstacle_distance_m{0.0};    // 0 이하면 장애물 없음
};

// 각 상한이 얼마였는지. 로그로 보면 무엇 때문에 느린지 바로 안다.
struct SpeedGovernorReport
{
  float64 curvature_limit_mps{0.0};
  float64 visibility_limit_mps{0.0};
  float64 width_limit_mps{0.0};
  float64 obstacle_limit_mps{0.0};
  float64 blended_mps{0.0};
};

// 두 상한을 부드럽게 섞는다. 차이가 softness 보다 크면 사실상 min 이다.
[[nodiscard]] float64 SoftMinimum(float64 left, float64 right, float64 softness) noexcept;

// 이번 프레임의 목표 속도. 최소·최대 클램프까지 마친 값.
[[nodiscard]] float64 GovernSpeed(
  const SpeedGovernorInput & input, const ControlParameters & control,
  const SpeedGovernorParameters & parameters, SpeedGovernorReport & report) noexcept;

#endif  // AMET_PLANNING_CONTROL__CONTROL__SPEED_GOVERNOR_HPP_
