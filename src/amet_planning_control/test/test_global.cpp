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

TEST(StartGate, WaitsUntilTrueSignal)
{
  StartGate gate;
  EXPECT_FALSE(gate.released());
  gate.Update(false);
  EXPECT_FALSE(gate.released());
  gate.Update(true);
  EXPECT_TRUE(gate.released());
}

TEST(StartGate, IgnoresFalseAfterRelease)
{
  StartGate gate;
  gate.Update(true);
  gate.Update(false);
  EXPECT_TRUE(gate.released());
}

TEST(StartGate, CanBeBypassedForDevelopment)
{
  StartGate gate(false);
  EXPECT_TRUE(gate.released());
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

TEST(GlobalCalculation, DetectsSharpCornerAtPathDistance)
{
  const std::vector<Point2D> path = {
    {0.10, 0.0}, {0.40, 0.0}, {0.60, 0.0}, {0.60, 0.30}};
  const auto corner = DetectCornerAhead(path, 1.0, 60.0 * c_PI / 180.0);
  ASSERT_TRUE(corner.detected);
  EXPECT_NEAR(corner.distance_m, 0.60, 1.0e-12);
  EXPECT_NEAR(corner.heading_change_rad, 0.5 * c_PI, 1.0e-12);
}

TEST(GlobalCalculation, RejectsStraightPathAsCorner)
{
  const std::vector<Point2D> path = {{0.10, 0.0}, {0.50, 0.0}, {1.0, 0.0}};
  EXPECT_FALSE(DetectCornerAhead(path, 1.0, 60.0 * c_PI / 180.0).detected);
}
