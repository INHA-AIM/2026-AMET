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

TEST(GlobalCalculation, LookaheadTargetExtrapolatesPastShortPath)
{
  const std::vector<Point2D> path = {
    {0.20, 0.0},
    {0.23, 0.0},
    {0.23, 0.10},
  };
  const auto projection = FindClosestPathProjection(path, 0.0);
  // 경로 총 길이(0.03 + 0.10 = 0.13m)보다 ld(0.20m)가 더 길다 — 마지막 구간 방향으로
  // 부족한 0.07m 만큼 마지막 점 너머로 목표점을 외삽해야 한다.
  const auto target = FindLookaheadPathTarget(path, projection, 0.20);

  ASSERT_TRUE(target.valid);
  EXPECT_NEAR(target.point.x, 0.23, 1e-12);
  EXPECT_NEAR(target.point.y, 0.17, 1e-12);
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

TEST(GlobalCalculation, SelectsDrivingModeFromUpcomingHeadingChange)
{
  const float64 s_curve_threshold = 10.0 * c_PI / 180.0;
  const float64 corner_threshold = 85.0 * c_PI / 180.0;

  const auto straight = SelectDrivingMode(
    {{0.2, 0.0}, {1.0, 0.0}, {2.0, 0.0}}, false, 2.0,
    s_curve_threshold, corner_threshold);
  const auto s_curve = SelectDrivingMode(
    {{0.2, 0.0}, {0.7, 0.0}, {1.2, 0.5}}, false, 2.0,
    s_curve_threshold, corner_threshold);
  const auto corner = SelectDrivingMode(
    {{0.2, 0.0}, {0.7, 0.0}, {0.7, 1.0}}, false, 2.0,
    s_curve_threshold, corner_threshold);
  const auto right_corner = SelectDrivingMode(
    {{0.2, 0.0}, {0.7, 0.0}, {0.7, -1.0}}, false, 2.0,
    s_curve_threshold, corner_threshold);

  EXPECT_EQ(straight.mode, DrivingMode::kStraight);
  EXPECT_EQ(s_curve.mode, DrivingMode::kSCurve);
  EXPECT_EQ(corner.mode, DrivingMode::kCorner);
  EXPECT_EQ(right_corner.mode, DrivingMode::kRightCorner);
  EXPECT_NEAR(s_curve.maximum_heading_change_rad, 45.0 * c_PI / 180.0, 1e-12);
  EXPECT_NEAR(corner.maximum_heading_change_rad, c_PI / 2.0, 1e-12);
  EXPECT_NEAR(corner.signed_maximum_heading_change_rad, c_PI / 2.0, 1e-12);
  EXPECT_NEAR(right_corner.signed_maximum_heading_change_rad, -c_PI / 2.0, 1e-12);
}

TEST(GlobalCalculation, ClassifiesLargeTurnsByDirection)
{
  const float64 heading = 100.0 * c_PI / 180.0;
  const auto left = SelectDrivingMode(
    {{0.2, 0.0}, {0.7, 0.0},
      {0.7 + 0.5 * std::cos(heading), 0.5 * std::sin(heading)}}, false, 2.0,
    10.0 * c_PI / 180.0, 85.0 * c_PI / 180.0);
  const auto right = SelectDrivingMode(
    {{0.2, 0.0}, {0.7, 0.0},
      {0.7 + 0.5 * std::cos(-heading), 0.5 * std::sin(-heading)}}, false, 2.0,
    10.0 * c_PI / 180.0, 85.0 * c_PI / 180.0);

  EXPECT_EQ(left.mode, DrivingMode::kCorner);
  EXPECT_EQ(right.mode, DrivingMode::kRightCorner);
  EXPECT_EQ(DrivingModeName(right.mode), "r_corner");
  EXPECT_NEAR(left.signed_maximum_heading_change_rad, heading, 1e-12);
  EXPECT_NEAR(right.signed_maximum_heading_change_rad, -heading, 1e-12);
}

TEST(GlobalCalculation, ObstacleModeOverridesPathShape)
{
  const auto selected = SelectDrivingMode(
    {{0.2, 0.0}, {1.0, 0.0}, {2.0, 0.0}}, true, 2.0,
    10.0 * c_PI / 180.0, 85.0 * c_PI / 180.0);

  EXPECT_EQ(selected.mode, DrivingMode::kObstacle);
  EXPECT_EQ(DrivingModeName(selected.mode), "obstacle");
}

TEST(GlobalCalculation, SmoothNinetyDegreeBendAccumulatesIntoCornerMode)
{
  std::vector<Point2D> path{{0.2, 0.0}};
  for (int heading_deg = 0; heading_deg <= 85; heading_deg += 5) {
    const float64 heading_rad = static_cast<float64>(heading_deg) * c_PI / 180.0;
    path.push_back(Point2D{
      path.back().x + 0.1 * std::cos(heading_rad),
      path.back().y + 0.1 * std::sin(heading_rad)});
  }

  const auto selected = SelectDrivingMode(
    path, false, 2.0, 10.0 * c_PI / 180.0,
    85.0 * c_PI / 180.0);

  EXPECT_EQ(selected.mode, DrivingMode::kCorner);
  EXPECT_GE(selected.maximum_heading_change_rad, 85.0 * c_PI / 180.0);
}
