#include <cmath>
#include <stdexcept>
#include "Control/control.hpp"
#include "gtest/gtest.h"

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
