#include <vector>

#include "amet_lidar_perception/obstacle_detector.hpp"
#include "gtest/gtest.h"

namespace
{
using amet_lidar_perception::DetectedObstacle;
using amet_lidar_perception::HeldObstacle;
using amet_lidar_perception::HoldResultToTuples;
using amet_lidar_perception::UpdateHold;

TEST(ObstacleHold, MatchResetsFramesSinceSeenAndUpdatesPosition)
{
  const std::vector<HeldObstacle> recent{{1.00, 0.00, 0.22, 2}};
  const std::vector<DetectedObstacle> detections{{1.05, 0.02, 0.22}};
  const auto updated = UpdateHold(recent, detections, 0.3, 3);
  ASSERT_EQ(updated.size(), 1U);
  EXPECT_DOUBLE_EQ(updated.front().x, 1.05);
  EXPECT_DOUBLE_EQ(updated.front().y, 0.02);
  EXPECT_EQ(updated.front().frames_since_seen, 0);
}

TEST(ObstacleHold, MissIncrementsFramesSinceSeen)
{
  const std::vector<HeldObstacle> recent{{1.00, 0.00, 0.22, 0}};
  const auto updated = UpdateHold(recent, {}, 0.3, 3);
  ASSERT_EQ(updated.size(), 1U);
  EXPECT_EQ(updated.front().frames_since_seen, 1);
}

TEST(ObstacleHold, HeldObstacleKeepsLastKnownPositionWhileWithinHoldFrames)
{
  const std::vector<HeldObstacle> recent{{1.00, 0.00, 0.22, 2}};
  const auto updated = UpdateHold(recent, {}, 0.3, 3);
  ASSERT_EQ(updated.size(), 1U);
  EXPECT_DOUBLE_EQ(updated.front().x, 1.00);
  EXPECT_DOUBLE_EQ(updated.front().y, 0.00);
  EXPECT_EQ(updated.front().frames_since_seen, 3);
}

TEST(ObstacleHold, ExpiresPastHoldFrames)
{
  const std::vector<HeldObstacle> recent{{1.00, 0.00, 0.22, 3}};
  const auto updated = UpdateHold(recent, {}, 0.3, 3);
  EXPECT_TRUE(updated.empty());
}

TEST(ObstacleHold, NewDetectionAppearsImmediatelyWithoutConfirmDelay)
{
  const std::vector<DetectedObstacle> detections{{2.00, 0.50, 0.22}};
  const auto updated = UpdateHold({}, detections, 0.3, 3);
  ASSERT_EQ(updated.size(), 1U);
  EXPECT_DOUBLE_EQ(updated.front().x, 2.00);
  EXPECT_DOUBLE_EQ(updated.front().y, 0.50);
  EXPECT_EQ(updated.front().frames_since_seen, 0);
}

TEST(ObstacleHold, HeldObstacleHasNoIdField)
{
  // Aggregate-initializes with exactly (x, y, radius, frames_since_seen) — an
  // id field would change this to a 5-member aggregate and fail to compile.
  const HeldObstacle obstacle{1.0, 2.0, 0.2, 0};
  EXPECT_DOUBLE_EQ(obstacle.x, 1.0);
  EXPECT_EQ(obstacle.frames_since_seen, 0);
}

TEST(ObstacleHold, IsPureAndDoesNotMutateInput)
{
  const std::vector<HeldObstacle> recent{{1.00, 0.00, 0.22, 0}};
  const std::vector<DetectedObstacle> detections{{1.05, 0.02, 0.22}};

  const auto first = UpdateHold(recent, detections, 0.3, 3);
  const auto second = UpdateHold(recent, detections, 0.3, 3);

  ASSERT_EQ(first.size(), second.size());
  EXPECT_DOUBLE_EQ(first.front().x, second.front().x);
  EXPECT_DOUBLE_EQ(first.front().y, second.front().y);
  EXPECT_EQ(first.front().frames_since_seen, second.front().frames_since_seen);

  // recent_obstacles itself must remain untouched by the call.
  ASSERT_EQ(recent.size(), 1U);
  EXPECT_DOUBLE_EQ(recent.front().x, 1.00);
  EXPECT_EQ(recent.front().frames_since_seen, 0);
}

TEST(ObstacleHold, RemovedExactlyOnFrameAfterHoldFramesConsecutiveMisses)
{
  std::vector<HeldObstacle> recent{{1.00, 0.00, 0.22, 0}};
  constexpr int kHoldFrames = 3;

  for (int miss = 1; miss <= kHoldFrames; ++miss) {
    recent = UpdateHold(recent, {}, 0.3, kHoldFrames);
    ASSERT_EQ(recent.size(), 1U) << "should still be held on miss " << miss;
    EXPECT_EQ(recent.front().frames_since_seen, miss);
  }

  recent = UpdateHold(recent, {}, 0.3, kHoldFrames);
  EXPECT_TRUE(recent.empty()) << "should be dropped on the " << (kHoldFrames + 1) << "th miss";
}

TEST(ObstacleHold, HoldResultToTuplesExtractsPositionAndRadiusOnly)
{
  const std::vector<HeldObstacle> held{{1.0, -2.0, 0.22, 1}, {0.5, 0.5, 0.17, 0}};
  const auto tuples = HoldResultToTuples(held);
  ASSERT_EQ(tuples.size(), 2U);
  EXPECT_DOUBLE_EQ(tuples[0].x, 1.0);
  EXPECT_DOUBLE_EQ(tuples[0].y, -2.0);
  EXPECT_DOUBLE_EQ(tuples[0].radius, 0.22);
  EXPECT_DOUBLE_EQ(tuples[1].x, 0.5);
}

TEST(ObstacleHold, GreedyMatchUsesEachDetectionAtMostOnce)
{
  const std::vector<HeldObstacle> recent{{1.00, 0.00, 0.22, 0}, {1.02, 0.00, 0.22, 0}};
  const std::vector<DetectedObstacle> detections{{1.01, 0.00, 0.22}};
  const auto updated = UpdateHold(recent, detections, 0.3, 3);
  ASSERT_EQ(updated.size(), 2U);

  int matched_count = 0;
  int held_count = 0;
  for (const auto & obstacle : updated) {
    if (obstacle.frames_since_seen == 0) {
      ++matched_count;
    } else {
      ++held_count;
    }
  }
  EXPECT_EQ(matched_count, 1);
  EXPECT_EQ(held_count, 1);
}
}  // namespace
