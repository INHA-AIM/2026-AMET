#include <stdexcept>
#include "CollisionCheck/collision_check.hpp"
#include "Planning/planning.hpp"
#include "gtest/gtest.h"
namespace
{
PlanningLane StraightReference() {PlanningLane l; l.valid = true; l.confidence = 1.0; l.path = {{0.2, 0.0}, {0.6, 0.0}, {1.0, 0.0}}; return l;}
}

TEST(Planning, ChoosesCenterPathWhenItIsSafe)
{
  const auto r = PlanLocalPath(StraightReference(), {}, PlanningParameters{});
  ASSERT_TRUE(r.valid()); EXPECT_DOUBLE_EQ(r.selected_lateral_offset_m, 0.0);
}
TEST(Planning, SamplesLocalPathFromPerceptionCenterline)
{
  PlanningLane perception_lane;
  perception_lane.valid = true;
  perception_lane.confidence = 0.9;
  perception_lane.path = {
    {0.15, 0.02}, {0.45, 0.05}, {0.75, 0.13}, {1.05, 0.27}, {1.35, 0.48}};

  PlanningParameters parameters;
  parameters.candidate_path_count = 3U;
  parameters.planning_horizon_m = 1.0;
  parameters.path_sample_spacing_m = 0.10;

  const auto expected = SampleReferencePath(perception_lane.path, parameters);
  const auto result = PlanLocalPath(perception_lane, {}, parameters);

  ASSERT_TRUE(result.valid());
  EXPECT_DOUBLE_EQ(result.selected_lateral_offset_m, 0.0);
  ASSERT_EQ(result.selected_lane.path.size(), expected.size());
  for (std::size_t index = 0U; index < expected.size(); ++index) {
    EXPECT_NEAR(result.selected_lane.path[index].x, expected[index].x, 1.0e-12);
    EXPECT_NEAR(result.selected_lane.path[index].y, expected[index].y, 1.0e-12);
  }
}
TEST(Planning, LongPreviewCostMovesSelectionAwayFromFutureCollisionDirection)
{
  PlanningParameters parameters;
  parameters.candidate_path_count = 3U;
  const auto result = PlanLocalPathWithPreviewCosts(
    StraightReference(), {}, parameters, {0.0, 100.0, 0.0});

  ASSERT_TRUE(result.valid());
  EXPECT_NE(result.selected_lateral_offset_m, 0.0);
}
TEST(Planning, LongPreviewCostSpreadsToTwoNeighborCandidatesPerSide)
{
  PlanningParameters parameters;
  parameters.candidate_path_count = 5U;
  parameters.preview_cost_spread_candidates = 2U;
  parameters.preview_cost_spread_decay = 0.65;
  const auto result = PlanLocalPathWithPreviewCosts(
    StraightReference(), {}, parameters, {0.0, 0.0, 100.0, 0.0, 0.0});

  ASSERT_TRUE(result.valid());
  EXPECT_NEAR(std::abs(result.selected_lateral_offset_m), 0.12, 1.0e-12);
}
TEST(Planning, PreferredAvoidanceSidePreventsLeftRightSwitching)
{
  PlanningParameters parameters;
  parameters.candidate_path_count = 5U;
  const auto result = PlanLocalPathWithPreviewCosts(
    StraightReference(), {}, parameters, {}, 1, 200.0);

  ASSERT_TRUE(result.valid());
  EXPECT_GT(result.selected_lateral_offset_m, 0.0);
}
TEST(Planning, DetectsOnlyObstacleInsideSymmetricCenterBand)
{
  const auto path = StraightReference().path;
  EXPECT_TRUE(HasCenteredObstacle(path, {{0U, 0.5, 0.13, 0.12}}, 1.2, 0.13));
  EXPECT_TRUE(HasCenteredObstacle(path, {{0U, 0.5, -0.13, 0.12}}, 1.2, 0.13));
  EXPECT_FALSE(HasCenteredObstacle(path, {{0U, 0.5, 0.14, 0.12}}, 1.2, 0.13));
  EXPECT_FALSE(HasCenteredObstacle(path, {{0U, -0.2, 0.0, 0.12}}, 1.2, 0.13));
}
TEST(Planning, RunsLocalPlannerOnlyWhenLidarReportsObstacle)
{
  const PlanningParameters parameters;
  const auto reference = StraightReference().path;
  EXPECT_FALSE(ShouldRunLocalPlanner(reference, {}, parameters));
  EXPECT_TRUE(ShouldRunLocalPlanner(
    reference, {Obstacle2D{0U, 0.5, 0.0, 0.1}}, parameters));
}
TEST(Planning, RearObstacleDoesNotActivateLocalPlanner)
{
  const PlanningParameters parameters;
  EXPECT_FALSE(ShouldRunLocalPlanner(
    StraightReference().path, {Obstacle2D{0U, -0.5, 0.0, 0.17}}, parameters));
}
TEST(Planning, SideObstacleOutsideFuturePathDoesNotActivateLocalPlanner)
{
  const PlanningParameters parameters;
  EXPECT_FALSE(ShouldRunLocalPlanner(
    StraightReference().path, {Obstacle2D{0U, 0.0, 0.5, 0.17}}, parameters));
}
TEST(Planning, TrackOutObstacleOnCurvedFuturePathActivatesLocalPlanner)
{
  const PlanningParameters parameters;
  const std::vector<Point2D> corner_exit_path{
    {0.2, 0.0}, {0.6, 0.0}, {0.9, 0.2}, {0.9, 0.6}};
  EXPECT_TRUE(ShouldRunLocalPlanner(
    corner_exit_path, {Obstacle2D{0U, 0.9, 0.5, 0.17}}, parameters));
}
TEST(Planning, SamplesFromClosestGlobalRouteProjection)
{
  const std::vector<Point2D> map_route{
    {0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}};
  const auto global_path = BuildVehicleFrameGlobalPath(
    map_route, VehiclePose2D{0.5, 0.1, 0.0}, 1.0);
  ASSERT_TRUE(global_path.valid);

  PlanningParameters parameters;
  parameters.path_sample_spacing_m = 0.25;
  parameters.planning_horizon_m = 0.5;
  const auto sampled = SampleReferencePath(global_path.path, parameters);

  ASSERT_GE(sampled.size(), 3U);
  EXPECT_NEAR(sampled.front().x, 0.0, 1e-12);
  EXPECT_NEAR(sampled.front().y, -0.1, 1e-12);
  EXPECT_NEAR(sampled[1].x, 0.25, 1e-12);
  EXPECT_NEAR(sampled[1].y, -0.1, 1e-12);
}
TEST(Planning, SelectsMinimumCostPathWhenObstacleCoversLattice)
{
  const Obstacle2D o{0U, 0.5, 0.0, 1.0};
  const auto r = PlanLocalPath(StraightReference(), {o}, PlanningParameters{});
  EXPECT_TRUE(r.valid());
  EXPECT_EQ(r.collision_free_count, 0U);
  EXPECT_DOUBLE_EQ(r.selected_lateral_offset_m, 0.0);
}
TEST(Planning, SelectsLeastOverlappingLateralPathWhenEveryCandidateCollides)
{
  const Obstacle2D o{0U, 0.7, 0.0, 0.10};
  const auto r = PlanLocalPath(StraightReference(), {o}, PlanningParameters{});

  ASSERT_TRUE(r.valid());
  EXPECT_EQ(r.collision_free_count, 0U);
  EXPECT_NE(r.selected_lateral_offset_m, 0.0);
  EXPECT_LT(r.candidates.front().obstacle_collision_ratio,
    r.candidates[5].obstacle_collision_ratio);
}
TEST(Planning, PenalizesBlockedCenterAndSelectsLateralPath)
{
  const Obstacle2D o{0U, 1.0, 0.0, 0.05};
  const auto r = PlanLocalPath(StraightReference(), {o}, PlanningParameters{});
  ASSERT_TRUE(r.valid());
  EXPECT_NE(r.selected_lateral_offset_m, 0.0);
  ASSERT_EQ(r.candidates.size(), 11U);
  EXPECT_TRUE(r.candidates[5].collision);
}
TEST(Planning, AddsCostForNonDrivablePathPointsWithoutRejectingPath)
{
  DrivableGrid grid;
  grid.resolution_m = 0.1;
  grid.x_min_m = 0.0;
  grid.y_min_m = 0.0;
  grid.width = 2U;
  grid.height = 1U;
  grid.data = {0, 100};
  PlanningParameters parameters;
  parameters.drivable_area_weight = 6.0;

  const double cost = CalculateDrivableAreaCost(
    {{0.05, 0.05}, {0.15, 0.05}}, grid, parameters);
  EXPECT_DOUBLE_EQ(cost, 3.0);
}
TEST(Planning, UsesCollidingPathPointRatioAsObstacleCost)
{
  PlanningParameters parameters;
  parameters.obstacle_collision_weight = 100.0;
  const std::vector<Point2D> path{{0.0, 0.0}, {0.5, 0.0}, {1.0, 0.0}};
  const std::vector<Obstacle2D> obstacles{{0U, 0.5, 0.0, 0.0}};

  const std::size_t collision_count = CountCollidingPathPoints(path, obstacles);
  const double collision_cost = CalculateObstacleCollisionCost(
    collision_count, path.size(), parameters);

  EXPECT_EQ(collision_count, 1U);
  EXPECT_NEAR(collision_cost, 100.0 / 3.0, 1e-9);
}
TEST(Planning, CandidateCountMustBeOdd)
{
  PlanningParameters p; p.candidate_path_count = 8;
  EXPECT_THROW(ValidatePlanningParameters(p), std::invalid_argument);
}
