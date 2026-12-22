#include <cmath>
#include <stdexcept>

#include "Planning/path_memory.hpp"
#include "gtest/gtest.h"

namespace
{
PlanningLane Lane(std::initializer_list<Point2D> points, uint64 sequence)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  lane.path = points;
  lane.heading_rad = 0.0;
  lane.frame_sequence = sequence;
  return lane;
}

PerceivedTrackGeometry Geometry(const PlanningLane & center)
{
  PerceivedTrackGeometry geometry;
  geometry.track_center = center;
  return geometry;
}

PerceivedTrackGeometry FullGeometry(double centre_y, uint64 sequence)
{
  PerceivedTrackGeometry geometry;
  geometry.track_center = Lane(
    {{0.2, centre_y}, {0.5, centre_y}, {0.8, centre_y}}, sequence);
  geometry.left_track_boundary = Lane(
    {{0.2, centre_y + 0.35}, {0.5, centre_y + 0.35}, {0.8, centre_y + 0.35}}, sequence);
  geometry.left_lane_center = Lane(
    {{0.2, centre_y + 0.175}, {0.5, centre_y + 0.175}, {0.8, centre_y + 0.175}}, sequence);
  geometry.right_lane_center = Lane(
    {{0.2, centre_y - 0.175}, {0.5, centre_y - 0.175}, {0.8, centre_y - 0.175}}, sequence);
  geometry.right_track_boundary = Lane(
    {{0.2, centre_y - 0.35}, {0.5, centre_y - 0.35}, {0.8, centre_y - 0.35}}, sequence);
  return geometry;
}

OdomPose2D Pose(double x, double y = 0.0, double yaw = 0.0)
{
  return OdomPose2D{true, x, y, yaw};
}
}  // namespace

TEST(PathMemory, TransformUsesTranslationAndHeading)
{
  const Point2D translated = TransformPointBetweenPoses({1.0, 0.0}, Pose(0.0), Pose(0.2));
  EXPECT_NEAR(translated.x, 0.8, 1.0e-9);
  EXPECT_NEAR(translated.y, 0.0, 1.0e-9);
  const Point2D rotated = TransformPointBetweenPoses(
    {1.0, 0.0}, Pose(0.0), Pose(0.0, 0.0, c_PI / 2.0));
  EXPECT_NEAR(rotated.x, 0.0, 1.0e-9);
  EXPECT_NEAR(rotated.y, -1.0, 1.0e-9);
}

TEST(PathMemory, CurrentPrefixWinsAndOnlyMissingTailIsAppended)
{
  TrackPathMemory memory;
  PathMemoryReport report;
  const auto long_lane = Lane({{0.2, 0.0}, {0.4, 0.0}, {0.6, 0.0}, {0.8, 0.0}}, 1U);
  const auto initial = memory.Apply(
    Geometry(long_lane), Pose(0.0), 0.0, PathMemoryParameters{}, report);
  ASSERT_TRUE(initial.track_center.valid);
  const auto short_lane = Lane({{0.15, 0.05}, {0.30, 0.04}}, 2U);
  const auto output = memory.Apply(
    Geometry(short_lane), Pose(0.05), 0.1, PathMemoryParameters{}, report);
  ASSERT_GT(output.track_center.path.size(), short_lane.path.size());
  EXPECT_EQ(report.extended_lane_count, 1U);
  EXPECT_DOUBLE_EQ(output.track_center.path.front().y, 0.05);
  EXPECT_GT(output.track_center.path.back().x, short_lane.path.back().x);
}

TEST(PathMemory, InvalidFrameIsFilledOnlyInsideRetentionTime)
{
  TrackPathMemory memory;
  PathMemoryParameters parameters;
  parameters.retention_sec = 0.2;
  PathMemoryReport report;
  const auto initial = memory.Apply(Geometry(Lane({{0.2, 0.0}, {0.6, 0.0}}, 1U)),
    Pose(0.0), 0.0, parameters, report);
  ASSERT_TRUE(initial.track_center.valid);
  auto filled = memory.Apply(PerceivedTrackGeometry{}, Pose(0.02), 0.1, parameters, report);
  EXPECT_TRUE(filled.track_center.valid);
  EXPECT_EQ(report.filled_lane_count, 1U);
  auto expired = memory.Apply(PerceivedTrackGeometry{}, Pose(0.04), 0.3, parameters, report);
  EXPECT_FALSE(expired.track_center.valid);
}

TEST(PathMemory, PoseDiscontinuityClearsMemory)
{
  TrackPathMemory memory;
  PathMemoryReport report;
  const auto initial = memory.Apply(Geometry(Lane({{0.2, 0.0}, {0.6, 0.0}}, 1U)),
    Pose(0.0), 0.0, PathMemoryParameters{}, report);
  ASSERT_TRUE(initial.track_center.valid);
  const auto output = memory.Apply(
    PerceivedTrackGeometry{}, Pose(2.0), 0.1, PathMemoryParameters{}, report);
  EXPECT_TRUE(report.reset_for_pose_discontinuity);
  EXPECT_FALSE(output.track_center.valid);
}

TEST(PathMemory, SingleValidButJumpedCorridorUsesWholePreviousGeometry)
{
  TrackPathMemory memory;
  PathMemoryReport report;
  const auto initial = memory.Apply(
    FullGeometry(0.0, 1U), Pose(0.0), 0.0, PathMemoryParameters{}, report);
  ASSERT_TRUE(initial.track_center.valid);

  const auto held = memory.Apply(
    FullGeometry(0.20, 2U), Pose(0.0), 0.07, PathMemoryParameters{}, report);
  ASSERT_TRUE(report.rejected_temporal_jump);
  EXPECT_EQ(report.jump_confirmation_count, 1U);
  EXPECT_NEAR(held.track_center.path.front().y, 0.0, 1.0e-9);
  EXPECT_NEAR(held.left_track_boundary.path.front().y, 0.35, 1.0e-9);
  EXPECT_NEAR(held.right_track_boundary.path.front().y, -0.35, 1.0e-9);
}

TEST(PathMemory, PersistentNewCorridorIsAcceptedAfterTwoDistinctFrames)
{
  TrackPathMemory memory;
  PathMemoryReport report;
  const auto initial = memory.Apply(
    FullGeometry(0.0, 1U), Pose(0.0), 0.0, PathMemoryParameters{}, report);
  ASSERT_TRUE(initial.track_center.valid);
  const auto first = memory.Apply(
    FullGeometry(0.20, 2U), Pose(0.0), 0.07, PathMemoryParameters{}, report);
  ASSERT_TRUE(report.rejected_temporal_jump);
  EXPECT_NEAR(first.track_center.path.front().y, 0.0, 1.0e-9);

  const auto accepted = memory.Apply(
    FullGeometry(0.20, 3U), Pose(0.0), 0.14, PathMemoryParameters{}, report);
  EXPECT_FALSE(report.rejected_temporal_jump);
  EXPECT_NEAR(accepted.track_center.path.front().y, 0.20, 1.0e-9);
}

TEST(PathMemory, RepeatingSameControlFrameDoesNotConfirmJump)
{
  TrackPathMemory memory;
  PathMemoryReport report;
  const auto initial = memory.Apply(
    FullGeometry(0.0, 1U), Pose(0.0), 0.0, PathMemoryParameters{}, report);
  ASSERT_TRUE(initial.track_center.valid);
  const auto held = memory.Apply(
    FullGeometry(0.20, 2U), Pose(0.0), 0.07, PathMemoryParameters{}, report);
  ASSERT_TRUE(held.track_center.valid);
  const auto repeated = memory.Apply(
    FullGeometry(0.20, 2U), Pose(0.0), 0.08, PathMemoryParameters{}, report);
  EXPECT_TRUE(report.rejected_temporal_jump);
  EXPECT_EQ(report.jump_confirmation_count, 1U);
  EXPECT_NEAR(repeated.track_center.path.front().y, 0.0, 1.0e-9);
}

TEST(PathMemory, InvalidParametersAreRejected)
{
  PathMemoryParameters parameters;
  parameters.retention_sec = -0.1;
  EXPECT_THROW(ValidatePathMemoryParameters(parameters), std::invalid_argument);
  parameters = PathMemoryParameters{};
  parameters.maximum_lateral_jump_m = 0.0;
  EXPECT_THROW(ValidatePathMemoryParameters(parameters), std::invalid_argument);
}
