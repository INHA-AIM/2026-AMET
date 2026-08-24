#include <cmath>
#include <filesystem>
#include <fstream>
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

TEST(GlobalCalculation, LoadsRouteWaypointsAndRemovesClosingDuplicate)
{
  const auto route_file = std::filesystem::temp_directory_path() /
    "amet_planning_control_route_test.json";
  {
    std::ofstream stream(route_file);
    stream << R"({"waypoints":[[0,0],[1,0],[1,1],[0,0]]})";
  }

  const auto route = LoadRouteWaypoints(route_file.string());
  std::filesystem::remove(route_file);

  ASSERT_EQ(route.size(), 3U);
  EXPECT_DOUBLE_EQ(route[0].x, 0.0);
  EXPECT_DOUBLE_EQ(route[1].x, 1.0);
  EXPECT_DOUBLE_EQ(route[2].y, 1.0);
}

TEST(GlobalCalculation, BuildsVehicleFramePathFromClosestRouteProjection)
{
  const std::vector<Point2D> route{{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}};
  const auto result = BuildVehicleFrameGlobalPath(
    route, VehiclePose2D{0.5, 0.1, 0.0}, 1.0);

  ASSERT_TRUE(result.valid);
  ASSERT_GE(result.path.size(), 2U);
  EXPECT_NEAR(result.distance_to_route_m, 0.1, 1.0e-12);
  EXPECT_NEAR(result.path.front().x, 0.0, 1.0e-12);
  EXPECT_NEAR(result.path.front().y, -0.1, 1.0e-12);
  EXPECT_NEAR(result.path.back().x, 1.0, 1.0e-12);
  EXPECT_NEAR(result.path.back().y, -0.1, 1.0e-12);
  EXPECT_NEAR(result.heading_rad, 0.0, 1.0e-12);
}

TEST(GlobalCalculation, RotatesMapRouteAndWrapsAcrossClosedEnd)
{
  const std::vector<Point2D> route{{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}};
  const auto result = BuildVehicleFrameGlobalPath(
    route, VehiclePose2D{0.0, 0.2, -c_PI / 2.0}, 0.5);

  ASSERT_TRUE(result.valid);
  ASSERT_GE(result.path.size(), 3U);
  EXPECT_EQ(result.route_segment_index, 3U);
  EXPECT_NEAR(result.path.front().x, 0.0, 1.0e-12);
  EXPECT_NEAR(result.path.back().x, 0.2, 1.0e-12);
  EXPECT_NEAR(result.path.back().y, 0.3, 1.0e-12);
}

TEST(GlobalCalculation, DetectsUpcomingCornerAndReturnsPathDistance)
{
  const std::vector<Point2D> path{{0.0, 0.0}, {0.5, 0.0}, {0.5, 0.5}};
  const auto corner = DetectUpcomingCorner(path, 1.0, 0.10);

  ASSERT_TRUE(corner.detected);
  EXPECT_NEAR(corner.distance_m, 0.5, 1.0e-12);
  EXPECT_GT(corner.curvature_per_m, 1.0);
}

TEST(GlobalCalculation, KeepsStraightPathOutOfCornerMode)
{
  const std::vector<Point2D> path{{0.0, 0.0}, {0.5, 0.0}, {1.0, 0.0}};
  const auto corner = DetectUpcomingCorner(path, 1.0, 0.10);

  EXPECT_FALSE(corner.detected);
}
