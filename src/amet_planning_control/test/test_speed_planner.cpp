#include <cmath>

#include "Control/control.hpp"
#include "Control/speed_planner.hpp"
#include "gtest/gtest.h"

namespace
{

PlanningLane StraightLane(uint64 sequence = 1U)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  lane.frame_sequence = sequence;
  for (int index = 0; index <= 20; ++index) {
    lane.path.push_back(Point2D{0.06 * index, 0.0});
  }
  return lane;
}

PlanningLane ArcLane(double radius, uint64 sequence = 1U, double straight_prefix = 0.0)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  lane.frame_sequence = sequence;
  if (straight_prefix > 0.0) {
    for (int index = 0; index <= 5; ++index) {
      lane.path.push_back(Point2D{straight_prefix * index / 5.0, 0.0});
    }
  } else {
    lane.path.push_back(Point2D{0.0, 0.0});
  }
  const double start = straight_prefix;
  for (int index = 1; index <= 20; ++index) {
    const double arc = 0.04 * index;
    const double angle = arc / radius;
    lane.path.push_back(Point2D{
      start + radius * std::sin(angle), radius * (1.0 - std::cos(angle))});
  }
  return lane;
}

ControlParameters FastControl()
{
  ControlParameters parameters;
  parameters.cruise_speed_mps = 1.5;
  parameters.maximum_speed_mps = 1.5;
  parameters.minimum_speed_mps = 0.0;
  parameters.maximum_acceleration_mps2 = 10.0;
  parameters.maximum_deceleration_mps2 = 1.0;
  parameters.maximum_lateral_acceleration_mps2 = 100.0;
  return parameters;
}

}  // namespace

TEST(CurvatureSpeedPlanner, StraightPathKeepsCruiseSpeed)
{
  CurvatureSpeedPlanner planner;
  const auto plan = planner.Update(
    StraightLane(), 0.5, FastControl(), CurvatureSpeedPlannerParameters{});
  ASSERT_TRUE(plan.valid);
  EXPECT_FALSE(plan.limited_by_curvature);
  EXPECT_NEAR(plan.speed_limit_mps, 1.5, 1e-9);
  EXPECT_NEAR(plan.robust_curvature_m_inv, 0.0, 1e-9);
}

TEST(CurvatureSpeedPlanner, TightCurveLimitsSpeedFromFirstFrame)
{
  CurvatureSpeedPlanner planner;
  auto parameters = CurvatureSpeedPlannerParameters{};
  parameters.planned_lateral_acceleration_mps2 = 0.8;
  const auto plan = planner.Update(ArcLane(0.5), 0.8, FastControl(), parameters);
  ASSERT_TRUE(plan.valid);
  EXPECT_TRUE(plan.limited_by_curvature);
  EXPECT_NEAR(plan.robust_curvature_m_inv, 2.0, 0.03);
  EXPECT_LT(plan.speed_limit_mps, 0.8);
  EXPECT_FALSE(plan.corner_active);  // state waits for the second distinct frame
}

TEST(CurvatureSpeedPlanner, BrakingEnvelopeAllowsEarlierApproachToBeFaster)
{
  CurvatureSpeedPlanner near_planner;
  CurvatureSpeedPlanner far_planner;
  const auto near = near_planner.Update(
    ArcLane(0.5), 0.8, FastControl(), CurvatureSpeedPlannerParameters{});
  const auto far = far_planner.Update(
    ArcLane(0.5, 1U, 0.45), 0.8, FastControl(), CurvatureSpeedPlannerParameters{});
  ASSERT_TRUE(near.valid); ASSERT_TRUE(far.valid);
  EXPECT_GT(far.corner_distance_m, near.corner_distance_m);
  EXPECT_GT(far.speed_limit_mps, near.speed_limit_mps);
}

TEST(CurvatureSpeedPlanner, PointEightCruiseUsesCurveLimitWhilePointSixMayNotNeedIt)
{
  auto control = FastControl();
  const auto lane = ArcLane(0.56);  // 약 1.79 /m, 18deg 경로 한계 바로 아래
  control.cruise_speed_mps = 0.60;
  control.maximum_speed_mps = 0.80;
  CurvatureSpeedPlanner slow_planner;
  const auto slow = slow_planner.Update(
    lane, 0.60, control, CurvatureSpeedPlannerParameters{});
  ASSERT_TRUE(slow.valid);
  EXPECT_FALSE(slow.limited_by_curvature);
  EXPECT_NEAR(slow.speed_limit_mps, 0.60, 1.0e-9);

  control.cruise_speed_mps = 0.80;
  CurvatureSpeedPlanner fast_planner;
  const auto fast = fast_planner.Update(
    lane, 0.80, control, CurvatureSpeedPlannerParameters{});
  ASSERT_TRUE(fast.valid);
  EXPECT_TRUE(fast.limited_by_curvature);
  EXPECT_LT(fast.speed_limit_mps, 0.70);
  EXPECT_GT(fast.speed_limit_mps, 0.60);
}

TEST(CurvatureSpeedPlanner, HysteresisCountsDistinctPerceptionFrames)
{
  CurvatureSpeedPlanner planner;
  const auto control = FastControl();
  const CurvatureSpeedPlannerParameters parameters;
  EXPECT_FALSE(planner.Update(ArcLane(0.5, 1U), 0.5, control, parameters).corner_active);
  EXPECT_FALSE(planner.Update(ArcLane(0.5, 1U), 0.5, control, parameters).corner_active);
  EXPECT_TRUE(planner.Update(ArcLane(0.5, 2U), 0.5, control, parameters).corner_active);
  EXPECT_TRUE(planner.Update(StraightLane(3U), 0.5, control, parameters).corner_active);
  EXPECT_TRUE(planner.Update(StraightLane(4U), 0.5, control, parameters).corner_active);
  EXPECT_FALSE(planner.Update(StraightLane(5U), 0.5, control, parameters).corner_active);
}

TEST(CurvatureSpeedPlanner, StanleyAndPurePursuitUseTheSameLongitudinalPlan)
{
  CurvatureSpeedPlanner planner;
  auto control = FastControl();
  const auto lane = ArcLane(0.7);
  const auto plan = planner.Update(lane, 0.5, control, CurvatureSpeedPlannerParameters{});
  const auto stanley = AdvancedStanleyControl(
    lane, 0.5, 0.5, 0.0, 0.1, control, plan.speed_limit_mps);
  const auto pp = AdaptivePurePursuitControl(
    lane, 0.5, 0.5, 0.0, 0.1, control, plan.speed_limit_mps);
  ASSERT_TRUE(stanley.valid()); ASSERT_TRUE(pp.valid());
  EXPECT_NEAR(stanley.linear_velocity_mps, pp.linear_velocity_mps, 1e-12);
  EXPECT_NE(stanley.steering_angle_rad, pp.steering_angle_rad);
}

TEST(CurvatureSpeedPlanner, InvalidRangeIsRejected)
{
  auto parameters = CurvatureSpeedPlannerParameters{};
  parameters.corner_exit_curvature_m_inv = parameters.corner_enter_curvature_m_inv;
  EXPECT_THROW(ValidateCurvatureSpeedPlannerParameters(parameters), std::invalid_argument);
}

TEST(CurvatureSpeedPlanner, DisabledPlannerPreservesLegacyTwoPointPath)
{
  CurvatureSpeedPlanner planner;
  CurvatureSpeedPlannerParameters parameters;
  parameters.enable = false;
  ControlParameters control;
  control.cruise_speed_mps = 0.7;
  control.maximum_speed_mps = 1.0;
  PlanningLane lane;
  lane.valid = true;
  lane.path = {{0.2, 0.0}, {0.5, 0.0}};

  const auto plan = planner.Update(lane, 0.2, control, parameters);
  EXPECT_TRUE(plan.valid);
  EXPECT_FALSE(plan.enabled);
  EXPECT_DOUBLE_EQ(plan.speed_limit_mps, 0.7);
}
