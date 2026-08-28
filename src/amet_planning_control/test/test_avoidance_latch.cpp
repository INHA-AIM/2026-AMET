#include <vector>

#include "Planning/avoidance_latch.hpp"
#include "gtest/gtest.h"

namespace
{

PlanningLane StraightLane(double y)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  for (int index = 1; index <= 7; ++index) {
    lane.path.push_back(Point2D{0.2 * index, y});
  }
  return lane;
}

PerceivedTrackGeometry FiveLines()
{
  PerceivedTrackGeometry lanes;
  lanes.track_center = StraightLane(0.0);
  lanes.left_lane_center = StraightLane(+0.18);
  lanes.right_lane_center = StraightLane(-0.18);
  lanes.left_track_boundary = StraightLane(+0.36);
  lanes.right_track_boundary = StraightLane(-0.36);
  return lanes;
}

Obstacle2D Cone(double x, double y, std::size_t id = 0U)
{
  return Obstacle2D{id, x, y, 0.14};
}

AvoidanceDecision Step(
  ObstacleAvoidanceLatch & latch, const PerceivedTrackGeometry & lanes,
  const std::vector<Obstacle2D> & obstacles, uint64 sequence)
{
  return latch.Update(
    lanes, obstacles, PlanningParameters{}, sequence, 0.1 * sequence,
    0.0, 0.0, 0.18);
}

}  // namespace

TEST(AvoidanceLatch, RequiresTwoDistinctLidarScansBeforeChangingLane)
{
  ObstacleAvoidanceLatch latch;
  const auto lanes = FiveLines();
  const auto first = Step(latch, lanes, {Cone(1.0, -0.08)}, 1U);
  EXPECT_EQ(first.phase, AvoidancePhase::kCandidate);
  EXPECT_FALSE(first.active);
  EXPECT_EQ(first.pick.role, TrackPathRole::kTrackCenter);

  // 같은 sequence로 20 Hz control timer만 한 번 더 돌아도 확인 횟수는 안 는다.
  const auto repeated = Step(latch, lanes, {Cone(1.0, -0.08)}, 1U);
  EXPECT_EQ(repeated.phase, AvoidancePhase::kCandidate);
  EXPECT_EQ(repeated.pick.role, TrackPathRole::kTrackCenter);

  const auto confirmed = Step(latch, lanes, {Cone(1.0, -0.08)}, 2U);
  EXPECT_TRUE(confirmed.active);
  EXPECT_EQ(confirmed.phase, AvoidancePhase::kAvoiding);
  EXPECT_NE(confirmed.pick.role, TrackPathRole::kTrackCenter);
}

TEST(AvoidanceLatch, DoesNotReturnToCentreBeforeOriginalConeIsPassed)
{
  ObstacleAvoidanceLatch latch;
  const auto lanes = FiveLines();
  Step(latch, lanes, {Cone(0.80, -0.08)}, 1U);
  const auto activated = Step(latch, lanes, {Cone(0.78, -0.08)}, 2U);
  ASSERT_EQ(activated.pick.role, TrackPathRole::kLeftEmergencyLimit);

  const std::vector<Obstacle2D> active_motion = {
    Cone(0.55, -0.15), Cone(0.30, -0.28), Cone(0.05, -0.34), Cone(-0.10, -0.34)};
  uint64 sequence = 3U;
  for (const auto & active : active_motion) {
    const auto decision = Step(
      latch, lanes, {active, Cone(1.20, 0.0, 1U)}, sequence++);
    EXPECT_TRUE(decision.active);
    EXPECT_EQ(decision.pick.role, TrackPathRole::kLeftEmergencyLimit);
  }
}

TEST(AvoidanceLatch, ConfirmedNextConeTransfersWithoutCentreReturn)
{
  ObstacleAvoidanceLatch latch;
  const auto lanes = FiveLines();
  Step(latch, lanes, {Cone(0.80, -0.08)}, 1U);
  Step(latch, lanes, {Cone(0.78, -0.08)}, 2U);

  const std::vector<Obstacle2D> active_motion = {
    Cone(0.55, -0.15), Cone(0.30, -0.28), Cone(0.05, -0.34),
    Cone(-0.10, -0.34), Cone(-0.15, -0.34)};
  AvoidanceDecision decision;
  uint64 sequence = 3U;
  for (const auto & active : active_motion) {
    // 다음 콘도 현재 회피 경로와 같은 쪽을 비우므로 중앙 복귀 없이 같은
    // left emergency limit로 넘겨받을 수 있다.
    decision = Step(latch, lanes, {active, Cone(1.20, -0.08, 1U)}, sequence++);
  }
  EXPECT_TRUE(decision.active);
  EXPECT_EQ(decision.phase, AvoidancePhase::kAvoiding);
  EXPECT_EQ(decision.pick.role, TrackPathRole::kLeftEmergencyLimit);
}

TEST(AvoidanceLatch, ReturnsToCentreOnlyAfterTwoSafePassScans)
{
  ObstacleAvoidanceLatch latch;
  const auto lanes = FiveLines();
  Step(latch, lanes, {Cone(0.80, -0.08)}, 1U);
  Step(latch, lanes, {Cone(0.78, -0.08)}, 2U);
  Step(latch, lanes, {Cone(0.55, -0.15)}, 3U);
  Step(latch, lanes, {Cone(0.30, -0.28)}, 4U);
  Step(latch, lanes, {Cone(0.05, -0.34)}, 5U);

  const auto first_pass = Step(latch, lanes, {Cone(-0.10, -0.34)}, 6U);
  EXPECT_TRUE(first_pass.active);
  EXPECT_EQ(first_pass.phase, AvoidancePhase::kPassConfirm);
  EXPECT_EQ(first_pass.pick.role, TrackPathRole::kLeftEmergencyLimit);

  const auto second_pass = Step(latch, lanes, {Cone(-0.15, -0.34)}, 7U);
  EXPECT_FALSE(second_pass.active);
  EXPECT_EQ(second_pass.phase, AvoidancePhase::kIdle);
  EXPECT_EQ(second_pass.pick.role, TrackPathRole::kTrackCenter);
}

TEST(AvoidanceLatch, SweptFootprintUsesVehicleRectangleAndMargin)
{
  const auto path = StraightLane(0.0).path;
  const PlanningParameters parameters;
  EXPECT_FALSE(IsSweptVehiclePathClear(path, {Cone(0.40, 0.19)}, parameters));
  EXPECT_TRUE(IsSweptVehiclePathClear(path, {Cone(0.40, 0.30)}, parameters));
}

TEST(AvoidanceLatch, OdomPredictionCanFinishPassAfterLidarOcclusion)
{
  ObstacleAvoidanceLatch latch;
  const auto lanes = FiveLines();
  PlanningParameters parameters;
  const auto candidate = latch.Update(
    lanes, {Cone(0.40, -0.08)}, parameters, 1U, 0.1, 0.60, 0.0, 0.18);
  EXPECT_EQ(candidate.phase, AvoidancePhase::kCandidate);
  auto decision = latch.Update(
    lanes, {Cone(0.34, -0.08)}, parameters, 2U, 0.2, 0.60, 0.0, 0.18);
  ASSERT_TRUE(decision.active);

  // 센서가 가려져도 timeout으로 즉시 푸는 것이 아니라, 마지막 LiDAR 위치를
  // odom으로 이동시켜 차체 직사각형 뒤에서 5 cm가 확보된 뒤에만 푼다.
  for (uint64 sequence = 3U; sequence <= 15U; ++sequence) {
    decision = latch.Update(
      lanes, {}, parameters, sequence, 0.1 * sequence, 0.60, 0.0, 0.18);
  }
  EXPECT_FALSE(decision.active);
  EXPECT_EQ(decision.phase, AvoidancePhase::kIdle);
  EXPECT_EQ(decision.pick.role, TrackPathRole::kTrackCenter);
}
