#include <cmath>
#include <stdexcept>
#include "CollisionCheck/collision_check.hpp"
#include "Planning/planning.hpp"
#include "gtest/gtest.h"
namespace
{
PlanningLane StraightReference() {PlanningLane l; l.valid = true; l.confidence = 1.0; l.path = {{0.2, 0.0}, {0.6, 0.0}, {1.0, 0.0}}; return l;}
PlanningLane StraightLane(double y)
{
  PlanningLane lane = StraightReference();
  for (auto & point : lane.path) point.y = y;
  return lane;
}

PerceivedLaneGeometry LaneGeometry()
{
  PerceivedLaneGeometry lanes;
  lanes.yellow = StraightLane(0.0);
  lanes.white_left = StraightLane(0.35);
  lanes.white_line1 = StraightLane(0.175);
  lanes.white_center = StraightLane(0.0);
  lanes.white_line2 = StraightLane(-0.175);
  lanes.white_right = StraightLane(-0.35);
  return lanes;
}
}

TEST(Planning, ChoosesCenterPathWhenItIsSafe)
{
  const auto r = PlanLocalPath(StraightReference(), {}, PlanningParameters{});
  ASSERT_TRUE(r.valid()); EXPECT_DOUBLE_EQ(r.selected_lateral_offset_m, 0.0);
}
TEST(Planning, LongPreviewCostMovesShortPathAwayFromFutureCollision)
{
  PlanningParameters parameters;
  parameters.candidate_path_count = 3U;
  parameters.preview_cost_spread_candidates = 0U;
  const auto result = PlanLocalPathWithPreviewCosts(
    StraightReference(), LaneGeometry(), {}, parameters, {0.0, 100.0, 0.0}, 0);

  ASSERT_TRUE(result.valid());
  EXPECT_NE(result.selected_lateral_offset_m, 0.0);
  EXPECT_FALSE(result.candidates[0].collision);
  EXPECT_FALSE(result.candidates[1].collision);
  EXPECT_FALSE(result.candidates[2].collision);
}

TEST(Planning, HeldAvoidanceDirectionBiasesOnlySafeCandidates)
{
  PlanningParameters parameters;
  parameters.candidate_path_count = 3U;
  const auto result = PlanLocalPathWithPreviewCosts(
    StraightReference(), LaneGeometry(), {}, parameters, {}, -1);

  ASSERT_TRUE(result.valid());
  EXPECT_EQ(result.preferred_avoidance_direction, -1);
  EXPECT_LT(result.selected_lateral_offset_m, 0.0);
}

TEST(Planning, SelectsMinimumCostPathWhenObstacleCoversLattice)
{
  const Obstacle2D o{0U, 0.5, 0.0, 1.0};
  const auto r = PlanLocalPath(StraightReference(), {o}, PlanningParameters{});
  EXPECT_FALSE(r.valid());
  EXPECT_EQ(r.collision_free_count, 0U);
  EXPECT_EQ(r.status, PlanningStatus::kNoSafePath);
}
TEST(Planning, EarlierShiftCanFindPathAroundCloseObstacle)
{
  const Obstacle2D obstacle{0U, 0.7, 0.10, 0.0};
  const auto result = PlanLocalPath(
    StraightReference(), LaneGeometry(), {obstacle}, PlanningParameters{});

  ASSERT_TRUE(result.valid());
  EXPECT_EQ(result.preferred_avoidance_direction, -1);
  EXPECT_LT(result.selected_lateral_offset_m, 0.0);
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

TEST(EgoAnchoredCandidate, StartsAtVehiclePoseWithForwardHeading)
{
  const std::vector<Point2D> reference{{0.30, 0.05}, {0.70, 0.05}, {1.50, 0.05}};
  const auto candidate = CalculateEgoAnchoredCandidatePath(
    reference, 0.30, 0.40, 1.20, 0.04);

  ASSERT_GE(candidate.size(), 3U);
  EXPECT_NEAR(candidate.front().x, 0.0, 1e-12);
  EXPECT_NEAR(candidate.front().y, 0.0, 1e-12);
  const double initial_heading = std::atan2(
    candidate[1].y - candidate[0].y,
    candidate[1].x - candidate[0].x);
  EXPECT_NEAR(initial_heading, 0.0, 0.02);
}

TEST(EgoAnchoredCandidate, ReachesRequestedOffsetsOnBothSides)
{
  const std::vector<Point2D> reference{{0.30, 0.0}, {0.70, 0.0}, {1.50, 0.0}};
  const auto left = CalculateEgoAnchoredCandidatePath(
    reference, 0.30, 0.40, 1.20, 0.04);
  const auto right = CalculateEgoAnchoredCandidatePath(
    reference, -0.30, 0.40, 1.20, 0.04);

  ASSERT_FALSE(left.empty());
  ASSERT_FALSE(right.empty());
  EXPECT_GT(left.back().y, 0.29);
  EXPECT_LT(right.back().y, -0.29);
}

TEST(EgoAnchoredCandidate, LimitsLengthFromVehicleOrigin)
{
  const std::vector<Point2D> reference{{0.30, 0.0}, {0.70, 0.0}, {2.00, 0.0}};
  const auto candidate = CalculateEgoAnchoredCandidatePath(
    reference, 0.20, 0.40, 1.20, 0.04);

  ASSERT_GE(candidate.size(), 2U);
  double length = 0.0;
  for (std::size_t index = 1U; index < candidate.size(); ++index) {
    length += std::hypot(
      candidate[index].x - candidate[index - 1U].x,
      candidate[index].y - candidate[index - 1U].y);
  }
  EXPECT_NEAR(length, 1.20, 1e-9);
}

TEST(EgoAnchoredCandidate, PlanLocalPathReturnsVehicleAnchoredLane)
{
  const auto result = PlanLocalPath(StraightReference(), {}, PlanningParameters{});

  ASSERT_TRUE(result.valid());
  ASSERT_GE(result.selected_lane.path.size(), 2U);
  EXPECT_NEAR(result.selected_lane.path.front().x, 0.0, 1e-12);
  EXPECT_NEAR(result.selected_lane.path.front().y, 0.0, 1e-12);
}

TEST(ObstacleProjection, UsesPathNormalForLeftAndRight)
{
  const std::vector<Point2D> path{{0.0, 0.0}, {1.0, 0.0}};
  const auto left = ProjectObstacleToPath({1U, 0.4, 0.12, 0.0}, path);
  const auto right = ProjectObstacleToPath({2U, 0.6, -0.08, 0.0}, path);

  ASSERT_TRUE(left.valid);
  ASSERT_TRUE(right.valid);
  EXPECT_NEAR(left.longitudinal_m, 0.4, 1e-9);
  EXPECT_NEAR(left.lateral_m, 0.12, 1e-9);
  EXPECT_NEAR(right.lateral_m, -0.08, 1e-9);
  EXPECT_FALSE(ProjectObstacleToPath({3U, -0.1, 0.0, 0.0}, path).valid);
}

TEST(BoundaryAllowance, AllowsSmallOverrunButRejectsLargerDeparture)
{
  const auto lanes = LaneGeometry();
  EXPECT_TRUE(IsCandidateWithinWhiteBoundaries(
    {{0.2, 0.38}, {0.6, 0.38}}, lanes.white_left, lanes.white_right, 0.04));
  EXPECT_FALSE(IsCandidateWithinWhiteBoundaries(
    {{0.2, 0.42}, {0.6, 0.42}}, lanes.white_left, lanes.white_right, 0.04));
}

TEST(Planning, AvoidsRightObstacleToLeft)
{
  const Obstacle2D obstacle{0U, 0.7, -0.10, 0.0};
  const auto result = PlanLocalPath(
    StraightReference(), LaneGeometry(), {obstacle}, PlanningParameters{});

  ASSERT_TRUE(result.valid());
  EXPECT_EQ(result.preferred_avoidance_direction, 1);
  EXPECT_GT(result.selected_lateral_offset_m, 0.0);
}

TEST(ReferenceSmoothing, RoundsCornerAndPreservesEndpoints)
{
  PlanningLane corner;
  corner.valid = true;
  corner.heading_rad = 0.0;
  corner.path = {{0.0, 0.0}, {0.4, 0.0}, {0.4, 0.4}, {0.8, 0.4}};
  PerceivedLaneGeometry lanes;

  PlanningParameters parameters;
  parameters.planning_horizon_m = 2.0;
  parameters.path_sample_spacing_m = 0.01;
  const auto smoothed = SmoothReferenceLane(corner, lanes, {}, parameters);

  ASSERT_GT(smoothed.path.size(), corner.path.size());
  EXPECT_NEAR(smoothed.path.front().x, corner.path.front().x, 1e-9);
  EXPECT_NEAR(smoothed.path.front().y, corner.path.front().y, 1e-9);
  EXPECT_NEAR(smoothed.path.back().x, corner.path.back().x, 0.05);
  EXPECT_NEAR(smoothed.path.back().y, corner.path.back().y, 0.05);
  bool found_rounded_point = false;
  for (const auto & point : smoothed.path) {
    if (point.x > 0.30 && point.x < 0.40 && point.y > 0.0 && point.y < 0.10) {
      found_rounded_point = true;
    }
  }
  EXPECT_TRUE(found_rounded_point);
}

TEST(ReferenceSmoothing, FallsBackWhenRoundedPathCrossesWhiteBoundary)
{
  PlanningLane corner;
  corner.valid = true;
  corner.heading_rad = 0.0;
  corner.path = {{0.0, 0.0}, {0.4, 0.0}, {0.4, 0.4}, {0.8, 0.4}};
  PerceivedLaneGeometry lanes;
  lanes.white_left = StraightLane(0.02);

  const auto smoothed = SmoothReferenceLane(corner, lanes, {}, PlanningParameters{});

  EXPECT_EQ(smoothed.path.size(), corner.path.size());
  EXPECT_DOUBLE_EQ(smoothed.path[1].x, corner.path[1].x);
  EXPECT_DOUBLE_EQ(smoothed.path[1].y, corner.path[1].y);
}

TEST(ReferenceSelection, PrefersYellowWhenAllLanesAreUsable)
{
  const auto selected = SelectReferenceLane(LaneGeometry(), {}, PlanningParameters{});
  ASSERT_TRUE(selected.valid());
  EXPECT_EQ(selected.source, LaneSource::kYellow);
}

TEST(ReferenceSelection, KeepsYellowAsGeometryWhenObstacleBlocksIt)
{
  const Obstacle2D obstacle{0U, 0.6, 0.0, 0.0};

  const auto selected = SelectReferenceLane(
    LaneGeometry(), {obstacle}, PlanningParameters{});

  ASSERT_TRUE(selected.valid());
  EXPECT_EQ(selected.source, LaneSource::kYellow);
}

TEST(ReferenceSelection, IgnoresObstacleBeyondPlanningHorizon)
{
  auto lanes = LaneGeometry();
  lanes.yellow.path.push_back({1.4, 0.0});
  const Obstacle2D obstacle{0U, 1.4, 0.0, 0.17};

  const auto selected = SelectReferenceLane(
    lanes, {obstacle}, PlanningParameters{});

  ASSERT_TRUE(selected.valid());
  EXPECT_EQ(selected.source, LaneSource::kYellow);
}

TEST(ReferenceSelection, IgnoresObstaclesAndKeepsGeometricReference)
{
  const Obstacle2D obstacle{0U, 0.6, 0.0, 0.40};

  const auto selected = SelectReferenceLane(
    LaneGeometry(), {obstacle}, PlanningParameters{});

  ASSERT_TRUE(selected.valid());
  EXPECT_EQ(selected.source, LaneSource::kYellow);
}

TEST(ReferenceSelection, DoesNotRejectLaneBecauseDrivableGridMarksEveryPointNonDrivable)
{
  auto lanes = LaneGeometry();
  lanes.drivable_grid.resolution_m = 1.0;
  lanes.drivable_grid.x_min_m = 0.0;
  lanes.drivable_grid.y_min_m = -1.0;
  lanes.drivable_grid.width = 2U;
  lanes.drivable_grid.height = 2U;
  lanes.drivable_grid.data = {100, 100, 100, 100};

  const auto selected = SelectReferenceLane(lanes, {}, PlanningParameters{});

  ASSERT_TRUE(selected.valid());
  EXPECT_EQ(selected.source, LaneSource::kYellow);
}

TEST(ReferenceSelection, FallsBackToWhiteCenterWhenYellowIsInvalid)
{
  auto lanes = LaneGeometry();
  lanes.yellow.valid = false;
  const auto selected = SelectReferenceLane(lanes, {}, PlanningParameters{});
  ASSERT_TRUE(selected.valid());
  EXPECT_EQ(selected.source, LaneSource::kWhiteCenter);
}

TEST(ReferenceSelection, FallsBackToLine1WhenCenterAndLine2AreInvalid)
{
  auto lanes = LaneGeometry();
  lanes.yellow.valid = false;
  lanes.white_center.valid = false;
  lanes.white_line2.valid = false;
  const auto selected = SelectReferenceLane(lanes, {}, PlanningParameters{});
  ASSERT_TRUE(selected.valid());
  EXPECT_EQ(selected.source, LaneSource::kWhiteLine1);
}

TEST(ReferenceSelection, RejectsLaneOutsideObservedWhiteBoundaryAndFallsBackToBoundary)
{
  auto lanes = LaneGeometry();
  lanes.yellow = StraightLane(0.40);
  lanes.white_center.valid = false;
  lanes.white_line1.valid = false;
  lanes.white_line2.valid = false;
  const auto selected = SelectReferenceLane(lanes, {}, PlanningParameters{});
  ASSERT_TRUE(selected.valid());
  EXPECT_EQ(selected.source, LaneSource::kWhiteLeft);
}

TEST(ReferenceSelection, FallsBackToNearestWhiteBoundaryWhenDerivedPathsAreInvalid)
{
  auto lanes = LaneGeometry();
  lanes.yellow.valid = false;
  lanes.white_center.valid = false;
  lanes.white_line1.valid = false;
  lanes.white_line2.valid = false;
  lanes.white_left = StraightLane(0.50);
  lanes.white_right = StraightLane(-0.30);
  const auto selected = SelectReferenceLane(lanes, {}, PlanningParameters{});
  ASSERT_TRUE(selected.valid());
  EXPECT_EQ(selected.source, LaneSource::kWhiteRight);
}

TEST(ReferenceSelection, FallsBackToOnlyVisibleWhiteBoundary)
{
  auto lanes = LaneGeometry();
  lanes.yellow.valid = false;
  lanes.white_center.valid = false;
  lanes.white_line1.valid = false;
  lanes.white_line2.valid = false;
  lanes.white_left.valid = false;
  const auto selected = SelectReferenceLane(lanes, {}, PlanningParameters{});
  ASSERT_TRUE(selected.valid());
  EXPECT_EQ(selected.source, LaneSource::kWhiteRight);
}

TEST(ReferenceSelection, ReturnsInvalidWhenEveryDrivingLaneIsInvalid)
{
  auto lanes = LaneGeometry();
  lanes.yellow.valid = false;
  lanes.white_center.valid = false;
  lanes.white_line1.valid = false;
  lanes.white_line2.valid = false;
  lanes.white_left.valid = false;
  lanes.white_right.valid = false;
  const auto selected = SelectReferenceLane(lanes, {}, PlanningParameters{});
  EXPECT_FALSE(selected.valid());
  EXPECT_EQ(selected.source, LaneSource::kNone);
}
