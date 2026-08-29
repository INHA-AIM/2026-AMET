#include <cmath>

#include "Planning/feasible_path_memory.hpp"
#include "Planning/path_conditioner.hpp"
#include "gtest/gtest.h"

namespace
{
PlanningLane Lane(double y, std::size_t count = 21U)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  lane.heading_rad = 0.0;
  lane.frame_sequence = 1U;
  for (std::size_t index = 0U; index < count; ++index) {
    lane.path.push_back({0.05 * static_cast<double>(index), y});
  }
  return lane;
}

OdomPose2D Pose(double x = 0.0, double y = 0.0, double yaw = 0.0)
{
  return OdomPose2D{true, x, y, yaw};
}

PathConditionerParameters Conditioner()
{
  PathConditionerParameters parameters;
  parameters.maximum_curvature_m_inv = 2.0;
  return parameters;
}
}  // namespace

TEST(FeasiblePathMemory, OdomCarriedPathIsReanchoredToTwentyOnePoints)
{
  FeasiblePathMemory memory;
  memory.Remember(Lane(0.0), TrackPathRole::kTrackCenter, Pose(), 0.0);
  FeasiblePathRecoveryReport report;
  const auto recovered = memory.Recover(
    Pose(0.05), 0.10, Lane(0.35, 6U), Lane(-0.35, 6U), {},
    TrackPathRole::kNone, PlanningParameters{}, Conditioner(),
    FeasiblePathMemoryParameters{}, report);
  ASSERT_TRUE(report.valid);
  ASSERT_EQ(recovered.path.size(), 21U);
  EXPECT_NEAR(recovered.path.front().x, 0.0, 1.0e-9);
  EXPECT_NEAR(recovered.path.front().y, 0.0, 1.0e-9);
}

TEST(FeasiblePathMemory, ActiveAvoidanceCannotRecoverDifferentLaneRole)
{
  FeasiblePathMemory memory;
  memory.Remember(Lane(0.175), TrackPathRole::kLeftLaneCenter, Pose(), 0.0);
  FeasiblePathRecoveryReport report;
  const auto recovered = memory.Recover(
    Pose(), 0.10, Lane(0.35, 6U), Lane(-0.35, 6U), {},
    TrackPathRole::kRightLaneCenter, PlanningParameters{}, Conditioner(),
    FeasiblePathMemoryParameters{}, report);
  EXPECT_FALSE(recovered.valid);
  EXPECT_TRUE(report.role_mismatch);
}

TEST(FeasiblePathMemory, RecoveredPathIsRejectedAgainstCurrentObstacle)
{
  FeasiblePathMemory memory;
  memory.Remember(Lane(0.0), TrackPathRole::kTrackCenter, Pose(), 0.0);
  FeasiblePathRecoveryReport report;
  const std::vector<Obstacle2D> obstacles{{1U, 0.45, 0.0, 0.14}};
  const auto recovered = memory.Recover(
    Pose(), 0.10, Lane(0.35, 6U), Lane(-0.35, 6U), obstacles,
    TrackPathRole::kNone, PlanningParameters{}, Conditioner(),
    FeasiblePathMemoryParameters{}, report);
  EXPECT_FALSE(recovered.valid);
  EXPECT_TRUE(report.collision);
}

TEST(FeasiblePathMemory, ExpiredPathCannotExtendItself)
{
  FeasiblePathMemory memory;
  memory.Remember(Lane(0.0), TrackPathRole::kTrackCenter, Pose(), 0.0);
  FeasiblePathRecoveryReport report;
  const auto recovered = memory.Recover(
    Pose(), 0.50, Lane(0.35, 6U), Lane(-0.35, 6U), {},
    TrackPathRole::kNone, PlanningParameters{}, Conditioner(),
    FeasiblePathMemoryParameters{}, report);
  EXPECT_FALSE(recovered.valid);
  EXPECT_TRUE(report.expired);
}
