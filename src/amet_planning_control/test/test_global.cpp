#include <cmath>
#include <stdexcept>

#include "Global/global.hpp"
#include "gtest/gtest.h"

TEST(GlobalCalculation, ClampValue)
{
  EXPECT_DOUBLE_EQ(ClampValue(2.0, -0.5, 0.5), 0.5);
  EXPECT_DOUBLE_EQ(ClampValue(-3.0, -1.0, 1.0), -1.0);
  EXPECT_THROW((void)ClampValue(0.0, 1.0, -1.0), std::invalid_argument);
}

TEST(GlobalCalculation, NormalizeAngle)
{
  EXPECT_NEAR(NormalizeAngle(3.0 * c_PI), c_PI, 1e-12);
  EXPECT_NEAR(NormalizeAngle(-3.0 * c_PI), -c_PI, 1e-12);
}

TEST(GlobalCalculation, ClosestProjectionUsesForwardPath)
{
  const std::vector<Point2D> path = {
    {0.2, 0.1},
    {0.5, 0.1},
    {1.0, 0.1},
  };
  const auto projection = FindClosestPathProjection(path, 0.0);
  ASSERT_TRUE(projection.valid);
  EXPECT_NEAR(projection.x, 0.2, 1e-12);
  EXPECT_NEAR(projection.y, 0.1, 1e-12);
  EXPECT_NEAR(projection.tangent_x, 1.0, 1e-12);
  EXPECT_EQ(projection.segment_index, 0U);
}

TEST(GlobalCalculation, DynamicLookaheadGrowsWithSpeedAndIsClamped)
{
  EXPECT_NEAR(DynamicLookaheadDistance(0.0, 0.12, 0.40, 1.0), 0.12, 1e-12);
  EXPECT_NEAR(DynamicLookaheadDistance(0.10, 0.12, 0.40, 1.0), 0.22, 1e-12);
  EXPECT_NEAR(DynamicLookaheadDistance(1.0, 0.12, 0.40, 1.0), 0.40, 1e-12);
}

TEST(GlobalCalculation, LookaheadTargetFollowsPathAroundCorner)
{
  const std::vector<Point2D> path = {
    {0.20, 0.0},
    {0.23, 0.0},
    {0.23, 0.30},
  };
  const auto projection = FindClosestPathProjection(path, 0.0);
  const auto target = FindLookaheadPathTarget(path, projection, 0.06);

  ASSERT_TRUE(target.valid);
  EXPECT_NEAR(target.point.x, 0.23, 1e-12);
  EXPECT_NEAR(target.point.y, 0.03, 1e-12);
  EXPECT_NEAR(target.tangent_x, 0.0, 1e-12);
  EXPECT_NEAR(target.tangent_y, 1.0, 1e-12);
}




TEST(GlobalCalculation, BicycleModelUsesConfiguredWheelbase)
{
  EXPECT_NEAR(
    BicycleYawRate(0.1, 0.1, 0.18),
    0.1 / 0.18 * std::tan(0.1),
    1e-12);
  EXPECT_THROW(
    (void)BicycleYawRate(0.1, 0.1, 0.0),
    std::invalid_argument);
}

// 출발 게이트는 초 하나로 세 가지를 표현한다.
TEST(StartGate, NegativeTimeoutWaitsForGreenForever)
{
  StartGate gate(-1.0);
  EXPECT_FALSE(gate.released());
  for (int i = 0; i < 1000; ++i) gate.Tick(0.05);   // 50 초
  EXPECT_FALSE(gate.released());
  gate.Update(true);
  EXPECT_TRUE(gate.released());
  EXPECT_FALSE(gate.timed_out());
}

TEST(StartGate, ZeroTimeoutStartsImmediately)
{
  StartGate gate(0.0);
  EXPECT_TRUE(gate.released());
}

TEST(StartGate, PositiveTimeoutOpensOnGreenFirst)
{
  StartGate gate(5.0);
  gate.Tick(1.0);
  EXPECT_FALSE(gate.released());
  gate.Update(true);
  EXPECT_TRUE(gate.released());
  EXPECT_FALSE(gate.timed_out());   // 시간이 아니라 초록이 열었다
}

TEST(StartGate, PositiveTimeoutOpensWithoutGreen)
{
  // 0.1 을 50 번 더하면 부동소수점 누적으로 4.999999999999998 이 된다.
  // 실제 dt 는 매 프레임 다르므로 문턱을 정확히 밟을 일은 없지만, 테스트가
  // 그 한 틱에 걸리지 않도록 여유를 두고 센다.
  StartGate gate(5.0);
  for (int i = 0; i < 49; ++i) gate.Tick(0.1);
  EXPECT_FALSE(gate.released());
  gate.Tick(0.1);
  gate.Tick(0.1);
  EXPECT_TRUE(gate.released());
  EXPECT_TRUE(gate.timed_out());
  EXPECT_NEAR(gate.waited_sec(), 5.1, 0.05);
}

TEST(StartGate, FalseSignalNeverClosesAnOpenGate)
{
  StartGate gate(5.0);
  gate.Update(true);
  gate.Update(false);
  EXPECT_TRUE(gate.released());
}
