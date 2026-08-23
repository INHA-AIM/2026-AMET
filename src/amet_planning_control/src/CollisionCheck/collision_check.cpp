#include "CollisionCheck/collision_check.hpp"

constexpr double EgoRadius = 0.22;


bool IsCollision(const Obstacle2D & obstacle)
{
  constexpr double vehicle_x = 0.0;
  constexpr double vehicle_y = 0.0;

  const double dx = vehicle_x - obstacle.x;
  const double dy = vehicle_y - obstacle.y;
  //const double collision_radius = EgoRadius + obstacle.radius;

  // 아래 Return문 사용할 때 이 Return문 주석처리하기
  return dx * dx + dy * dy
      <= 0.45 * 0.45;

  // Path 생성 시 일정 시간 간격으로 미래 위치에서의 충돌 판단 로직을 계속 실행한다면 아래 주석 해제하고 실험해보기
  // 검증 중 차량이 횡방향으로 너무 벗어나서 주행하면 이 로직 주석을 해제하고 위 return문 주석 넣고 실행하기
  // return dx * dx + dy * dy = = collision_radius * collision_radius;
}

// 추가 코멘트 남기자면,  Path 생성 시 일정 시간 간격으로 미래 위치에서의 충돌 판단 로직을 계속 실행해서, 미리 회피 경로로
// 차량이 거동한다면, EgoRadius를 0.17로 설정하고,
// return dx * dx + dy * dy = = collision_radius * collision_radius;
// 위 Return문을 사용해서 검증해보시면 바퀴가 차선을 넘어가는 거동을 줄일 것 같네요.