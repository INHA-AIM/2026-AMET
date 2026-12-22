#include <vector>

#include "Planning/avoidance_latch.hpp"
#include "Planning/path_conditioner.hpp"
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
  TrackConditionReport report;
  return ConditionTrackPaths(
    lanes, PlanningParameters{}, PathConditionerParameters{}, report);
}

Obstacle2D Cone(double x, double y, std::size_t id = 0U)
{
  return Obstacle2D{id, x, y, 0.14};
}

AvoidanceDecision Step(
  ObstacleAvoidanceLatch & latch, const PerceivedTrackGeometry & lanes,
  const std::vector<Obstacle2D> & obstacles, uint64 sequence,
  double speed_mps = 0.0, double yaw_rate_rps = 0.0)
{
  return latch.Update(
    lanes, obstacles, PlanningParameters{}, sequence, 0.1 * sequence,
    speed_mps, yaw_rate_rps, 0.18);
}

void ExpectVehicleAnchoredPath(const AvoidanceDecision & decision)
{
  ASSERT_TRUE(decision.pick.valid);
  ASSERT_EQ(decision.pick.lane.path.size(), 21U);
  EXPECT_DOUBLE_EQ(decision.pick.lane.path.front().x, 0.0);
  EXPECT_DOUBLE_EQ(decision.pick.lane.path.front().y, 0.0);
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
  Step(latch, lanes, {Cone(1.20, -0.08)}, 1U);
  const auto activated = Step(latch, lanes, {Cone(1.18, -0.08)}, 2U);
  ASSERT_TRUE(activated.pick.valid);
  ASSERT_NE(activated.pick.role, TrackPathRole::kTrackCenter);
  ExpectVehicleAnchoredPath(activated);
  const auto held_role = activated.pick.role;

  const std::vector<Obstacle2D> active_motion = {
    Cone(0.95, -0.15), Cone(0.70, -0.28), Cone(0.20, -0.34), Cone(-0.10, -0.34)};
  uint64 sequence = 3U;
  for (const auto & active : active_motion) {
    const auto decision = Step(
      latch, lanes, {active, Cone(1.35, 0.0, 1U)}, sequence++);
    EXPECT_TRUE(decision.active);
    EXPECT_NE(decision.phase, AvoidancePhase::kIdle);
    if (decision.pick.valid) {
      EXPECT_EQ(decision.pick.role, held_role);
      ExpectVehicleAnchoredPath(decision);
    }
  }
}

TEST(AvoidanceLatch, ConfirmedNextConeNeverForcesAnIntermediateCentreReturn)
{
  ObstacleAvoidanceLatch latch;
  const auto lanes = FiveLines();
  Step(latch, lanes, {Cone(1.20, -0.08)}, 1U);
  const auto activated = Step(latch, lanes, {Cone(1.18, -0.08)}, 2U);
  ASSERT_TRUE(activated.pick.valid);
  ASSERT_NE(activated.pick.role, TrackPathRole::kTrackCenter);
  const auto held_role = activated.pick.role;

  const std::vector<Obstacle2D> active_motion = {
    Cone(0.95, -0.15), Cone(0.70, -0.28), Cone(0.20, -0.34),
    Cone(-0.10, -0.34), Cone(-0.15, -0.34)};
  AvoidanceDecision decision;
  uint64 sequence = 3U;
  for (const auto & active : active_motion) {
    // 다음 콘도 현재 회피 경로와 같은 쪽을 비우므로 중앙 복귀 없이 같은
    // left emergency limit로 넘겨받을 수 있다.
    decision = Step(latch, lanes, {active, Cone(1.35, -0.08, 1U)}, sequence++);
  }
  EXPECT_TRUE(decision.active);
  EXPECT_NE(decision.phase, AvoidancePhase::kIdle);
  if (decision.pick.valid) {
    EXPECT_NE(decision.pick.role, TrackPathRole::kTrackCenter);
    EXPECT_EQ(decision.pick.role, held_role);
    ExpectVehicleAnchoredPath(decision);
  }
}

TEST(AvoidanceLatch, ReturnsToCentreOnlyAfterTwoSafePassScans)
{
  ObstacleAvoidanceLatch latch;
  const auto lanes = FiveLines();
  Step(latch, lanes, {Cone(1.20, -0.08)}, 1U);
  const auto activated = Step(latch, lanes, {Cone(1.18, -0.08)}, 2U);
  ASSERT_TRUE(activated.pick.valid);
  ASSERT_NE(activated.pick.role, TrackPathRole::kTrackCenter);
  const auto held_role = activated.pick.role;
  uint64 sequence = 3U;
  for (const auto & active : {
      Cone(0.95, -0.15), Cone(0.70, -0.28), Cone(0.45, -0.34),
      Cone(0.20, -0.34), Cone(-0.05, -0.34)})
  {
    Step(latch, lanes, {active}, sequence++);
  }
  // 뒤차축을 지난 것만으로는 부족하고, range도 다시 증가해야 통과 확인을 센다.
  const auto first_pass = Step(latch, lanes, {Cone(-0.25, -0.34)}, sequence++);
  EXPECT_TRUE(first_pass.active);
  EXPECT_EQ(first_pass.phase, AvoidancePhase::kPassConfirm);
  EXPECT_EQ(first_pass.pick.role, held_role);
  ExpectVehicleAnchoredPath(first_pass);

  const auto second_pass = Step(latch, lanes, {Cone(-0.35, -0.34)}, sequence++);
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

TEST(AvoidanceLatch, MissingLidarUsesOnlyRemainingOdomPassDistance)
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

  // 콘 ID나 거리 증가 추세 없이, 마지막으로 남은 종방향 거리만 odom 이동량으로
  // 줄인다. 실제로 그 거리만큼 이동하기 전에는 latch가 풀리지 않는다.
  for (uint64 sequence = 3U; sequence <= 7U; ++sequence) {
    decision = latch.Update(
      lanes, {}, parameters, sequence, 0.1 * sequence, 0.60, 0.0, 0.18);
    EXPECT_TRUE(decision.active);
  }
  for (uint64 sequence = 8U; sequence <= 15U; ++sequence) {
    decision = latch.Update(
      lanes, {}, parameters, sequence, 0.1 * sequence, 0.60, 0.0, 0.18);
  }
  EXPECT_FALSE(decision.active);
  EXPECT_EQ(decision.phase, AvoidancePhase::kIdle);
  EXPECT_EQ(decision.pick.role, TrackPathRole::kTrackCenter);
}

TEST(AvoidanceLatch, InvalidCurrentLanesStillExposeHeldAvoidanceState)
{
  ObstacleAvoidanceLatch latch;
  const auto lanes = FiveLines();
  Step(latch, lanes, {Cone(1.0, -0.08)}, 1U);
  const auto activated = Step(latch, lanes, {Cone(0.98, -0.08)}, 2U);
  ASSERT_TRUE(activated.active);
  ASSERT_NE(activated.held_role, TrackPathRole::kNone);

  const auto missing = Step(
    latch, PerceivedTrackGeometry{}, {Cone(0.90, -0.08)}, 3U);
  EXPECT_TRUE(missing.active);
  EXPECT_FALSE(missing.safe_to_drive);
  EXPECT_EQ(missing.phase, AvoidancePhase::kAvoiding);
  EXPECT_EQ(missing.held_role, activated.held_role);
}

TEST(AvoidanceLatch, ActiveAvoidanceChecksFrontLidarEvenWhenCameraSaysOutsideRoad)
{
  ObstacleAvoidanceLatch latch;
  auto lanes = FiveLines();
  lanes.drivable_grid.resolution_m = 0.10;
  lanes.drivable_grid.x_min_m = -0.20;
  lanes.drivable_grid.y_min_m = -1.0;
  lanes.drivable_grid.width = 20U;
  lanes.drivable_grid.height = 20U;
  lanes.drivable_grid.data.assign(400U, 100);  // visible, confirmed non-road

  // 중앙과 두 차로 중심을 함께 막아 왼쪽 emergency limit를 latch한다.
  Step(latch, lanes, {Cone(1.0, -0.08)}, 1U);
  const auto activated = Step(latch, lanes, {Cone(0.98, -0.08)}, 2U);
  ASSERT_TRUE(activated.active);
  ASSERT_EQ(activated.pick.role, TrackPathRole::kLeftEmergencyLimit);

  // 이 물체는 경계 및 grid가 모두 road 밖이라고 하므로 평상시 필터에서는
  // 사라지지만, emergency 경로의 직사각형 footprint와는 겹친다. latch 중에는
  // 원시 LiDAR를 사용하므로 안전하지 않은 중앙 복귀나 기존 경로를 내면 안 된다.
  const Obstacle2D camera_outside = Cone(0.70, 0.51, 9U);
  EXPECT_TRUE(KeepObstaclesOnRoad({camera_outside}, lanes).empty());
  const auto decision = Step(
    latch, lanes, {Cone(0.80, -0.08), camera_outside}, 3U);
  EXPECT_TRUE(decision.active);
  EXPECT_FALSE(decision.safe_to_drive);
  EXPECT_FALSE(decision.pick.valid);
  EXPECT_EQ(decision.held_role, TrackPathRole::kLeftEmergencyLimit);
}

TEST(AvoidanceLatch, SlalomReevaluatesDirectionOnlyAfterCurrentConePasses)
{
  ObstacleAvoidanceLatch latch;
  const auto lanes = FiveLines();
  constexpr std::size_t first_id = 10U;
  constexpr std::size_t next_id = 20U;

  Step(latch, lanes, {Cone(1.20, -0.08, first_id)}, 1U);
  auto decision = Step(
    latch, lanes, {Cone(1.14, -0.08, first_id)}, 2U);
  ASSERT_TRUE(decision.active);
  const auto first_role = decision.held_role;

  // 반대쪽 다음 콘이 먼저 보여도 현재 콘이 옆에 있는 동안은 회피 방향을
  // 바꾸지 않는다. 현재 방향이 막히면 유효한 중앙 명령 대신 creep을 요청한다.
  const std::vector<double> first_positions{0.95, 0.70, 0.45, 0.20, -0.05};
  uint64 sequence = 3U;
  for (const double first_x : first_positions) {
    const std::vector<Obstacle2D> scan{
      Cone(first_x, -0.34, first_id), Cone(first_x + 1.00, +0.18, next_id)};
    decision = Step(latch, lanes, scan, sequence++);
    ASSERT_TRUE(decision.active);
    EXPECT_EQ(decision.held_role, first_role);
    if (decision.safe_to_drive) {
      EXPECT_NE(decision.pick.role, TrackPathRole::kTrackCenter);
    }
  }

  // 첫 콘이 뒤차축과 차체 직사각형 여유를 두 scan 만족한 순간, 중앙 복귀
  // 경로가 다음 콘에 막혀 있으므로 현재 scan만으로 반대 회피 쪽을 다시 고른다.
  decision = Step(
    latch, lanes,
    {Cone(-0.12, -0.34, first_id), Cone(0.88, +0.18, next_id)}, sequence++);
  ASSERT_EQ(decision.phase, AvoidancePhase::kPassConfirm);
  EXPECT_EQ(decision.held_role, first_role);
  decision = Step(
    latch, lanes,
    {Cone(-0.20, -0.34, first_id), Cone(0.80, +0.18, next_id)}, sequence++);
  EXPECT_TRUE(decision.active);
  EXPECT_EQ(decision.phase, AvoidancePhase::kAvoiding);
  EXPECT_NE(decision.held_role, first_role);
  EXPECT_NE(decision.pick.role, TrackPathRole::kTrackCenter);
}
