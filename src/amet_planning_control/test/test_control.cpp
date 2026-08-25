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

TEST(AdvancedStanley, CornerLookaheadTargetsTheExitInsteadOfShrinking)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  lane.has_corner = true;
  lane.distance_to_corner_m = 0.20;
  lane.path = {{0.20, 0.0}, {0.50, 0.0}, {0.50, 0.80}};

  const auto command = AdvancedStanleyControl(
    lane, 0.25, 0.10, 0.0, 0.1, FastParameters());

  ASSERT_TRUE(command.valid());
  EXPECT_NEAR(command.lookahead_distance_m, 0.80, 1e-12);
  EXPECT_NEAR(command.target_point.x, 0.50, 1e-12);
  EXPECT_NEAR(command.target_point.y, 0.50, 1e-12);
}

TEST(AdvancedStanley, InvalidWheelbaseIsRejected)
{
  auto p = FastParameters(); p.wheelbase_m = 0.0; EXPECT_THROW(ValidateControlParameters(p), std::invalid_argument);
}
