#include <cmath>
#include <limits>
#include <vector>

#include "amet_lidar_perception/geometry.hpp"
#include "gtest/gtest.h"

namespace
{
using amet_lidar_perception::ClusterWidth;
using amet_lidar_perception::EstimateClusterCenter;
using amet_lidar_perception::FilterRangesByCompositeRoi;
using amet_lidar_perception::FilterRangesByRectangle;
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

TEST(Geometry, FilterRangesByRectangleKeepsOnlyPointsInsideRoi)
{
  constexpr double kHalfPi = 1.5707963267948966;
  // Four readings at 0, 90, 180, 270 degrees around the origin.
  const std::vector<float> ranges{1.0F, 1.0F, 1.0F, 0.5F};
  const auto filtered = FilterRangesByRectangle(
    ranges, 0.0, kHalfPi, 0.0, 0.0, 0.0, -0.2, 2.0, 0.6);
  ASSERT_EQ(filtered.size(), 4U);
  EXPECT_FLOAT_EQ(filtered[0], 1.0F);   // (1.0, 0.0): inside
  EXPECT_TRUE(std::isnan(filtered[1]));  // (0.0, 1.0): outside lateral half-width
  EXPECT_TRUE(std::isnan(filtered[2]));  // (-1.0, 0.0): outside rear bound
  EXPECT_FLOAT_EQ(filtered[3], 0.5F);   // (0.0, -0.5): inside
}

TEST(Geometry, FilterRangesByRectanglePreservesNonFiniteReadings)
{
  const std::vector<float> ranges{
    std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()};
  const auto filtered = FilterRangesByRectangle(
    ranges, 0.0, 1.0, 0.0, 0.0, 0.0, -0.2, 2.0, 0.6);
  EXPECT_TRUE(std::isnan(filtered[0]));
  EXPECT_TRUE(std::isinf(filtered[1]));
}

TEST(Geometry, CompositeRoiKeepsNearRearAndForwardButRejectsFarSide)
{
  constexpr double kHalfPi = 1.5707963267948966;
  // 0deg: forward box, 90deg: beyond both shapes, 180deg: near rear cap,
  // 270deg: outside the near disk and forward lateral limit.
  const std::vector<float> ranges{1.3F, 1.0F, 0.1F, 1.0F};
  const auto filtered = FilterRangesByCompositeRoi(
    ranges, 0.0, kHalfPi, 0.0, 0.0, 0.0,
    0.70, -0.20, 0.0, 1.40, 0.90);
  ASSERT_EQ(filtered.size(), 4U);
  EXPECT_FLOAT_EQ(filtered[0], 1.3F);
  EXPECT_TRUE(std::isnan(filtered[1]));
  EXPECT_FLOAT_EQ(filtered[2], 0.1F);
  EXPECT_TRUE(std::isnan(filtered[3]));
}

TEST(Geometry, CompositeRoiDropsPointPastRearPassThreshold)
{
  constexpr double kPi = 3.141592653589793;
  const auto filtered = FilterRangesByCompositeRoi(
    {0.21F}, kPi, 1.0, 0.0, 0.0, 0.0,
    0.70, -0.20, 0.0, 1.40, 0.90);
  ASSERT_EQ(filtered.size(), 1U);
  EXPECT_TRUE(std::isnan(filtered[0]));
}
}  // namespace
