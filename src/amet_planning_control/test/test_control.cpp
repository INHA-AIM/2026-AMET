#include <cmath>
#include <stdexcept>
#include "Control/control.hpp"
#include "gtest/gtest.h"

TEST(ControllerMode, ParsesExplicitModesAndRejectsUnknown)
{
  EXPECT_EQ(ParseControllerMode("stanley"), ControllerMode::kStanley);
  EXPECT_EQ(ParseControllerMode("pure_pursuit"), ControllerMode::kPurePursuit);
  EXPECT_EQ(ParseControllerMode("pp"), ControllerMode::kPurePursuit);
  EXPECT_THROW(static_cast<void>(ParseControllerMode("auto")), std::invalid_argument);
}

namespace
{
PlanningLane StraightLane(double y = 0.0) {PlanningLane l; l.valid = true; l.confidence = 1.0; l.path = {{0.2, y}, {0.5, y}, {1.0, y}}; return l;}
ControlParameters FastParameters() {ControlParameters p; p.maximum_acceleration_mps2 = 10.0; p.maximum_deceleration_mps2 = 10.0; return p;}
}

TEST(AdvancedStanley, CenteredPathCommandsStraightMotion)
{
  const auto c = AdvancedStanleyControl(StraightLane(), 0.1, 0.1, 0.0, 0.1, FastParameters());
  ASSERT_TRUE(c.valid()); EXPECT_NEAR(c.steering_angle_rad, 0.0, 1e-12); EXPECT_NEAR(c.angular_velocity_rps, 0.0, 1e-12);
}

TEST(AdvancedStanley, PathSideDeterminesTurnDirection)
{
  const auto p = FastParameters();
  const auto left = AdvancedStanleyControl(StraightLane(0.1), 0.1, 0.1, 0.0, 0.1, p);
  const auto right = AdvancedStanleyControl(StraightLane(-0.1), 0.1, 0.1, 0.0, 0.1, p);
  ASSERT_TRUE(left.valid()); ASSERT_TRUE(right.valid()); EXPECT_GT(left.angular_velocity_rps, 0.0); EXPECT_LT(right.angular_velocity_rps, 0.0);
}

TEST(AdvancedStanley, SteeringIsLimitedToTwentyDegrees)
{
  const auto c = AdvancedStanleyControl(StraightLane(1.0), 0.1, 0.1, 0.0, 0.1, FastParameters());
  ASSERT_TRUE(c.valid()); EXPECT_LE(std::abs(c.steering_angle_rad), 0.3490658504);
}

TEST(AdvancedStanley, SteeringRateAndYawRateAreAppliedDuringTracking)
{
  auto p = FastParameters();
  p.maximum_steering_rate_rps = 0.10;
  p.maximum_yaw_rate_rps = 0.004;
  const auto c = AdvancedStanleyControl(
    StraightLane(1.0), 0.1, 0.1, 0.0, 0.10, p);
  ASSERT_TRUE(c.valid());
  EXPECT_NEAR(c.steering_angle_rad, 0.01, 1.0e-12);
  EXPECT_NEAR(c.angular_velocity_rps, 0.004, 1.0e-12);
}

TEST(AdvancedStanley, InvalidWheelbaseIsRejected)
{
  auto p = FastParameters(); p.wheelbase_m = 0.0; EXPECT_THROW(ValidateControlParameters(p), std::invalid_argument);
}

TEST(AdaptivePurePursuit, CenteredPathCommandsStraightMotion)
{
  const auto c = AdaptivePurePursuitControl(
    StraightLane(), 0.1, 0.1, 0.0, 0.1, FastParameters());
  ASSERT_TRUE(c.valid());
  EXPECT_NEAR(c.steering_angle_rad, 0.0, 1e-12);
  EXPECT_NEAR(c.angular_velocity_rps, 0.0, 1e-12);
}

TEST(AdaptivePurePursuit, PathSideDeterminesTurnDirection)
{
  const auto p = FastParameters();
  const auto left = AdaptivePurePursuitControl(
    StraightLane(0.1), 0.2, 0.2, 0.0, 0.1, p);
  const auto right = AdaptivePurePursuitControl(
    StraightLane(-0.1), 0.2, 0.2, 0.0, 0.1, p);
  ASSERT_TRUE(left.valid()); ASSERT_TRUE(right.valid());
  EXPECT_GT(left.steering_angle_rad, 0.0);
  EXPECT_LT(right.steering_angle_rad, 0.0);
}

TEST(AdaptivePurePursuit, LookaheadGrowsWithSpeed)
{
  const auto p = FastParameters();
  const auto slow = AdaptivePurePursuitControl(
    StraightLane(), 0.0, 0.1, 0.0, 0.1, p);
  const auto fast = AdaptivePurePursuitControl(
    StraightLane(), 1.0, 0.1, 0.0, 0.1, p);
  ASSERT_TRUE(slow.valid()); ASSERT_TRUE(fast.valid());
  EXPECT_NEAR(slow.lookahead_distance_m, p.pure_pursuit_lookahead_min_m, 1e-12);
  EXPECT_NEAR(fast.lookahead_distance_m, p.pure_pursuit_lookahead_max_m, 1e-12);
  EXPECT_GT(fast.target_point.x, slow.target_point.x);
}

TEST(AdaptivePurePursuit, SteeringUsesSamePhysicalLimit)
{
  const auto c = AdaptivePurePursuitControl(
    StraightLane(1.0), 0.1, 0.1, 0.0, 0.1, FastParameters());
  ASSERT_TRUE(c.valid());
  EXPECT_LE(std::abs(c.steering_angle_rad), 0.3490658504);
}

TEST(AdaptivePurePursuit, SteeringRateAndYawRateAreAppliedDuringTracking)
{
  auto p = FastParameters();
  p.maximum_steering_rate_rps = 0.10;
  p.maximum_yaw_rate_rps = 0.004;
  const auto c = AdaptivePurePursuitControl(
    StraightLane(1.0), 0.1, 0.1, 0.0, 0.10, p);
  ASSERT_TRUE(c.valid());
  EXPECT_NEAR(c.steering_angle_rad, 0.01, 1.0e-12);
  EXPECT_NEAR(c.angular_velocity_rps, 0.004, 1.0e-12);
}

TEST(FiveLineRecovery, BlendsSparseDirectionIntoPreviousSteering)
{
  auto p = FastParameters();
  p.five_line_recovery_blend_ratio = 0.30;
  p.five_line_recovery_lookahead_m = 0.30;
  const auto c = FiveLineDirectionalRecoveryControl(
    StraightLane(0.15), -0.10, 0.05, 0.10, p);
  ASSERT_TRUE(c.valid());
  EXPECT_GT(c.steering_angle_rad, -0.10);
  EXPECT_LT(c.steering_angle_rad, p.maximum_steering_angle_rad);
  EXPECT_DOUBLE_EQ(c.linear_velocity_mps, 0.10);
  EXPECT_GT(c.angular_velocity_rps, -0.10 / p.wheelbase_m);
}

TEST(FiveLineRecovery, UsesTheSameSteeringRateAndYawRateLimits)
{
  auto p = FastParameters();
  p.five_line_recovery_blend_ratio = 1.0;
  p.maximum_steering_rate_rps = 0.10;
  p.maximum_yaw_rate_rps = 0.004;
  const auto c = FiveLineDirectionalRecoveryControl(
    StraightLane(1.0), 0.0, 0.10, 0.10, p);
  ASSERT_TRUE(c.valid());
  EXPECT_NEAR(c.steering_angle_rad, 0.01, 1.0e-12);
  EXPECT_NEAR(c.angular_velocity_rps, 0.004, 1.0e-12);
}

TEST(FiveLineRecovery, RejectsARearwardTarget)
{
  PlanningLane lane = StraightLane();
  lane.path = {{-0.5, 0.1}, {-0.2, 0.1}};
  const auto c = FiveLineDirectionalRecoveryControl(
    lane, 0.0, 0.05, 0.10, FastParameters());
  EXPECT_FALSE(c.valid());
}

TEST(FiveLineRecovery, BlendRatioOutsideUnitRangeIsRejected)
{
  auto p = FastParameters();
  p.five_line_recovery_blend_ratio = 1.01;
  EXPECT_THROW(ValidateControlParameters(p), std::invalid_argument);
}
