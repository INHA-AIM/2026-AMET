#include <cmath>
#include <stdexcept>

#include "Global/global.hpp"
#include "gtest/gtest.h"

TEST(GlobalCalculation, ClampValue)
{
  EXPECT_DOUBLE_EQ(amet_control::ClampValue(2.0, -0.5, 0.5), 0.5);
  EXPECT_DOUBLE_EQ(amet_control::ClampValue(-3.0, -1.0, 1.0), -1.0);
  EXPECT_THROW((void)amet_control::ClampValue(0.0, 1.0, -1.0), std::invalid_argument);
}

TEST(GlobalCalculation, NormalizeAngle)
{
  EXPECT_NEAR(amet_control::NormalizeAngle(3.0 * amet_control::c_PI), amet_control::c_PI, 1e-12);
  EXPECT_NEAR(amet_control::NormalizeAngle(-3.0 * amet_control::c_PI), -amet_control::c_PI, 1e-12);
}

TEST(GlobalCalculation, ClosestProjectionUsesForwardPath)
{
  const std::vector<amet_control::Point2D> path = {
    {0.2, 0.1},
    {0.5, 0.1},
    {1.0, 0.1},
  };
  const auto projection = amet_control::FindClosestPathProjection(path, 0.0);
  ASSERT_TRUE(projection.valid);
  EXPECT_NEAR(projection.x, 0.2, 1e-12);
  EXPECT_NEAR(projection.y, 0.1, 1e-12);
  EXPECT_NEAR(projection.tangent_x, 1.0, 1e-12);
  EXPECT_EQ(projection.segment_index, 0U);
}

TEST(GlobalCalculation, DynamicLookaheadGrowsWithSpeedAndIsClamped)
{
  EXPECT_NEAR(amet_control::DynamicLookaheadDistance(0.0, 0.12, 0.40, 1.0), 0.12, 1e-12);
  EXPECT_NEAR(amet_control::DynamicLookaheadDistance(0.10, 0.12, 0.40, 1.0), 0.22, 1e-12);
  EXPECT_NEAR(amet_control::DynamicLookaheadDistance(1.0, 0.12, 0.40, 1.0), 0.40, 1e-12);
}

TEST(GlobalCalculation, LookaheadTargetFollowsPathAroundCorner)
{
  const std::vector<amet_control::Point2D> path = {
    {0.20, 0.0},
    {0.23, 0.0},
    {0.23, 0.30},
  };
  const auto projection = amet_control::FindClosestPathProjection(path, 0.0);
  const auto target = amet_control::FindLookaheadPathTarget(path, projection, 0.06);

  ASSERT_TRUE(target.valid);
  EXPECT_NEAR(target.point.x, 0.23, 1e-12);
  EXPECT_NEAR(target.point.y, 0.03, 1e-12);
  EXPECT_NEAR(target.tangent_x, 0.0, 1e-12);
  EXPECT_NEAR(target.tangent_y, 1.0, 1e-12);
}

TEST(GlobalCalculation, BicycleModelUsesConfiguredWheelbase)
{
  EXPECT_NEAR(
    amet_control::BicycleYawRate(0.1, 0.1, 0.18),
    0.1 / 0.18 * std::tan(0.1),
    1e-12);
  EXPECT_THROW(
    (void)amet_control::BicycleYawRate(0.1, 0.1, 0.0),
    std::invalid_argument);
}

