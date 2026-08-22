#include <vector>

#include "amet_lidar_perception/obstacle_tracker.hpp"
#include "gtest/gtest.h"

namespace
{
using amet_lidar_perception::ObstacleTracker;
using amet_lidar_perception::Point2D;

TEST(ObstacleTracker, ConfirmsRepeatedDetectionAndKeepsId)
{
  ObstacleTracker tracker(0.3, 3, 1.0, 0.22);
  EXPECT_TRUE(tracker.Update({Point2D{1.0, 0.0}}, 0.0).empty());
  EXPECT_EQ(tracker.track_count(), 1U);
  ASSERT_EQ(tracker.DebugTracks().size(), 1U);
  EXPECT_FALSE(tracker.DebugTracks().front().confirmed);
  EXPECT_EQ(tracker.DebugTracks().front().hit_count, 1);
  EXPECT_TRUE(tracker.Update({Point2D{1.05, 0.0}}, 0.1).empty());
  const auto output = tracker.Update({Point2D{1.08, 0.0}}, 0.2);
  ASSERT_EQ(output.size(), 1U);
  EXPECT_EQ(output.front().id, 1);
  EXPECT_NEAR(output.front().x, 1.08, 1e-9);
  EXPECT_DOUBLE_EQ(output.front().radius, 0.22);
  EXPECT_DOUBLE_EQ(output.front().confidence, 1.0);
}

TEST(ObstacleTracker, KeepsConfirmedTrackAcrossBriefMissAndDeletesAfterTimeout)
{
  ObstacleTracker tracker(0.3, 1, 0.5, 0.22);
  const auto initial = tracker.Update({Point2D{1.0, 0.0}}, 1.0);
  ASSERT_EQ(initial.size(), 1U);
  const auto missed = tracker.Update({}, 1.2);
  ASSERT_EQ(missed.size(), 1U);
  EXPECT_EQ(missed.front().id, initial.front().id);
  EXPECT_TRUE(tracker.Update({}, 1.6).empty());
  EXPECT_EQ(tracker.track_count(), 0U);
}

TEST(ObstacleTracker, KeepsSeparatedConesOnDifferentIds)
{
  ObstacleTracker tracker(0.3, 1, 1.0, 0.22);
  auto output = tracker.Update({Point2D{1.0, -0.5}, Point2D{1.0, 0.5}}, 0.0);
  ASSERT_EQ(output.size(), 2U);
  EXPECT_NE(output[0].id, output[1].id);
  output = tracker.Update({Point2D{1.05, 0.48}, Point2D{1.02, -0.48}}, 0.1);
  ASSERT_EQ(output.size(), 2U);
  EXPECT_EQ(tracker.track_count(), 2U);
}

TEST(ObstacleTracker, DoesNotReuseDeletedIds)
{
  ObstacleTracker tracker(0.3, 1, 0.5, 0.22);
  const int first_id = tracker.Update({Point2D{1.0, 0.0}}, 0.0).front().id;
  tracker.Update({}, 1.0);
  const int next_id = tracker.Update({Point2D{2.0, 0.0}}, 1.1).front().id;
  EXPECT_GT(next_id, first_id);
}

TEST(ObstacleTracker, ResetsTracksWhenTimeMovesBackward)
{
  ObstacleTracker tracker(0.3, 1, 1.0, 0.22);
  const int first_id = tracker.Update({Point2D{1.0, 0.0}}, 10.0).front().id;
  const auto after_jump = tracker.Update({Point2D{1.0, 0.0}}, 2.0);
  ASSERT_EQ(after_jump.size(), 1U);
  EXPECT_GT(after_jump.front().id, first_id);
  EXPECT_EQ(tracker.track_count(), 1U);
}
}  // namespace
