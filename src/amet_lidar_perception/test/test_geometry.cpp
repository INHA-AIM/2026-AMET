#include <cmath>
#include <vector>

#include "amet_lidar_perception/geometry.hpp"
#include "gtest/gtest.h"

namespace
{
using amet_lidar_perception::ClusterWidth;
using amet_lidar_perception::EstimateClusterCenter;
using amet_lidar_perception::Point2D;
using amet_lidar_perception::PolarToCartesian;

TEST(Geometry, ConvertsPolarCoordinatesWithExtrinsics)
{
  constexpr double kHalfPi = 1.5707963267948966;
  const auto point = PolarToCartesian(0.0, 2.0, 0.5, -0.2, kHalfPi);
  EXPECT_NEAR(point.x, 0.5, 1e-9);
  EXPECT_NEAR(point.y, 1.8, 1e-9);
}

TEST(Geometry, FindsMaximumClusterWidth)
{
  EXPECT_DOUBLE_EQ(ClusterWidth({}), 0.0);
  EXPECT_NEAR(ClusterWidth({Point2D{0.0, 0.0}, Point2D{3.0, 4.0}}), 5.0, 1e-9);
}

TEST(Geometry, EstimatesCenterAwayFromLidar)
{
  const auto center = EstimateClusterCenter(
    {Point2D{1.0, 0.0}, Point2D{1.1, 0.1}}, Point2D{0.0, 0.0}, 0.12);
  EXPECT_NEAR(center.x, 1.12, 1e-9);
  EXPECT_NEAR(center.y, 0.0, 1e-9);
}

TEST(Geometry, RejectsEmptyCluster)
{
  EXPECT_THROW(EstimateClusterCenter({}, Point2D{}, 0.12), std::invalid_argument);
}
}  // namespace
