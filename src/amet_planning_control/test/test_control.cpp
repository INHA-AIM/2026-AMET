#include <cmath>
#include <stdexcept>
#include "Control/control.hpp"
#include "gtest/gtest.h"

namespace
{
PlanningLane StraightLane(double y = 0.0) {PlanningLane l; l.valid = true; l.confidence = 1.0; l.path = {{0.2, y}, {0.5, y}, {1.0, y}}; return l;}
ControlParameters FastParameters() {ControlParameters p; p.maximum_acceleration_mps2 = 10.0; p.maximum_deceleration_mps2 = 10.0; return p;}
}

TEST(AdvancedStanley, CenteredPathCommandsStraightMotion)
{
  const auto c = AdvancedStanleyControl(StraightLane(), 0.1, 0.1, 0.0, 0.1, FastParameters());
  ASSERT_TRUE(c.valid()); EXPECT_NEAR(c.steering_angle_rad, 0.0, 1e-12); EXPECT_NEAR(c.angular_velocity_rps, 0.0, 1e-12);
}

TEST(AdvancedStanley, PathSideDeterminesTurnDirection)
{
  const auto p = FastParameters();
  const auto left = AdvancedStanleyControl(StraightLane(0.1), 0.1, 0.1, 0.0, 0.1, p);
  const auto right = AdvancedStanleyControl(StraightLane(-0.1), 0.1, 0.1, 0.0, 0.1, p);
  ASSERT_TRUE(left.valid()); ASSERT_TRUE(right.valid()); EXPECT_GT(left.angular_velocity_rps, 0.0); EXPECT_LT(right.angular_velocity_rps, 0.0);
}

TEST(AdvancedStanley, SteeringIsLimitedToTwentyDegrees)
{
  const auto c = AdvancedStanleyControl(StraightLane(1.0), 0.1, 0.1, 0.0, 0.1, FastParameters());
  ASSERT_TRUE(c.valid()); EXPECT_LE(std::abs(c.steering_angle_rad), 0.3490658504);
}

// config/system.yaml 의 실제 주행 값. 기본값이 아니라 이 값으로 코너를 잰다.
ControlParameters RaceParameters()
{
  ControlParameters p;
  p.cruise_speed_mps = 0.5;
  p.corner_speed_mps = 0.15;
  p.corner_slow_distance_m = 1.00;
  p.corner_lookahead_m = 0.06;
  p.minimum_confidence = 0.0;
  p.maximum_speed_mps = 1.0;
  p.stanley_gain_low_speed = 21.0;
  p.maximum_yaw_rate_rps = 0.95;
  p.maximum_lateral_acceleration_mps2 = 0.40;
  return p;
}

// 왼쪽 90도 코너. 반경 0.5 m 원호.
PlanningLane CornerLane(bool has_corner, double distance_to_corner_m)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  lane.has_corner = has_corner;
  lane.distance_to_corner_m = distance_to_corner_m;
  for (int index = 0; index <= 16; ++index) {
    const double angle = (M_PI / 2.0) * static_cast<double>(index) / 16.0;
    lane.path.push_back(Point2D{0.2 + 0.5 * std::sin(angle), 0.5 * (1.0 - std::cos(angle))});
  }
  return lane;
}

// 순항 0.5 m/s 로 달리다 이 차선을 계속 보면서 몇 초 뒤 어디로 수렴하는가.
// 감속률 한계가 0.50 m/s^2 이라 한 스텝으로는 다 못 내려간다.
ControlCommand SettleOn(const PlanningLane & lane, const ControlParameters & p, int steps = 40)
{
  ControlCommand command;
  double speed = 0.5, steering = 0.0;
  for (int index = 0; index < steps; ++index) {
    command = AdvancedStanleyControl(lane, speed, speed, steering, 0.1, p);
    if (!command.valid()) return command;
    speed = command.linear_velocity_mps;
    steering = command.steering_angle_rad;
  }
  return command;
}

// 2026-08-26 시뮬 실측 회귀. has_corner 가 죽어 있던 동안 차는 0.445 m/s 로 90도
// 코너에 진입했고, yaw 가 클램프 0.80 에 0.9 초 붙은 채 바깥으로 밀렸다.
TEST(AdvancedStanley, CornerSlowsDownAndShortensLookahead)
{
  const auto p = RaceParameters();
  const auto corner = SettleOn(CornerLane(true, 0.40), p);
  ASSERT_TRUE(corner.valid());
  EXPECT_LE(corner.linear_velocity_mps, p.corner_speed_mps + 1.0e-9);
  EXPECT_NEAR(corner.lookahead_distance_m, p.corner_lookahead_m, 1.0e-12);

  // 같은 기하인데 코너 플래그만 없으면 예전 거동으로 돌아간다: 곡률 감속만
  // 걸려 훨씬 빠르고 lookahead 도 길다. 이 차이가 곧 수정의 효과다.
  const auto without = SettleOn(CornerLane(false, 0.0), p);
  ASSERT_TRUE(without.valid());
  EXPECT_GT(without.linear_velocity_mps, corner.linear_velocity_mps + 0.10);
  EXPECT_GT(without.lookahead_distance_m, corner.lookahead_distance_m);

  // 코너 속도에서는 최소 선회반경 0.495 m 를 내는 데 필요한 yaw 가
  // 0.15 / 0.495 = 0.303 rad/s 라 클램프 근처에도 가지 않는다.
  EXPECT_LT(std::abs(corner.angular_velocity_rps), p.maximum_yaw_rate_rps - 1.0e-9);
}

TEST(AdvancedStanley, YawClampDoesNotStealSteeringAuthority)
{
  // 클램프는 운동학 상한 위에 있어야 한다. 최대조향에서 횡가속 한계가 허용하는
  // 속도가 v = sqrt(a_lat / (tan(delta_max) / L)) 이고, 그때의 yaw 는
  // v * tan(delta_max) / L = sqrt(a_lat * tan(delta_max) / L) 다.
  const auto p = RaceParameters();
  const double curvature_max = std::tan(p.maximum_steering_angle_rad) / p.wheelbase_m;
  const double yaw_kinematic_max =
    std::sqrt(p.maximum_lateral_acceleration_mps2 * curvature_max);
  EXPECT_GT(p.maximum_yaw_rate_rps, yaw_kinematic_max);

  // 최대조향을 요구하는 상황에서 실제로 클램프에 물리지 않는다.
  const auto hard = AdvancedStanleyControl(StraightLane(1.0), 0.5, 0.5, 0.0, 0.1, p);
  ASSERT_TRUE(hard.valid());
  EXPECT_LT(std::abs(hard.angular_velocity_rps), p.maximum_yaw_rate_rps - 1.0e-9);
}

TEST(AdvancedStanley, InvalidWheelbaseIsRejected)
{
  auto p = FastParameters(); p.wheelbase_m = 0.0; EXPECT_THROW(ValidateControlParameters(p), std::invalid_argument);
}
