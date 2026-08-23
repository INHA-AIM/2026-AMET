#include <cmath>
#include <stdexcept>
#include "Control/control.hpp"
#include "gtest/gtest.h"
namespace
{
PlanningLane StraightLane(double y = 0.0) {PlanningLane l; l.valid = true; l.confidence = 1.0; l.path = {{0.2, y}, {0.5, y}, {1.0, y}}; return l;}
ControlParameters FastParameters() {ControlParameters p; p.maximum_acceleration_mps2 = 10.0; p.maximum_deceleration_mps2 = 10.0; return p;}
}
TEST(PurePursuitPd, CenteredPathCommandsStraightMotion)
{
  const auto c = PurePursuitPdControl(StraightLane(), 0.1, 0.1, 0.0, 0.0, 0.1, FastParameters());
  ASSERT_TRUE(c.valid()); EXPECT_NEAR(c.steering_angle_rad, 0.0, 1e-12); EXPECT_NEAR(c.angular_velocity_rps, 0.0, 1e-12);
}
TEST(PurePursuitPd, PathSideDeterminesTurnDirection)
{
  const auto p = FastParameters();
  const auto left = PurePursuitPdControl(StraightLane(0.1), 0.1, 0.1, 0.0, 0.0, 0.1, p);
  const auto right = PurePursuitPdControl(StraightLane(-0.1), 0.1, 0.1, 0.0, 0.0, 0.1, p);
  ASSERT_TRUE(left.valid()); ASSERT_TRUE(right.valid()); EXPECT_GT(left.angular_velocity_rps, 0.0); EXPECT_LT(right.angular_velocity_rps, 0.0);
}
TEST(PurePursuitPd, SteeringIsLimitedToTwentyDegrees)
{
  const auto c = PurePursuitPdControl(StraightLane(1.0), 0.1, 0.1, 0.0, 0.0, 0.1, FastParameters());
  ASSERT_TRUE(c.valid()); EXPECT_LE(std::abs(c.steering_angle_rad), 0.3490658504);
}
TEST(PurePursuitPd, InvalidWheelbaseIsRejected)
{
  auto p = FastParameters(); p.wheelbase_m = 0.0; EXPECT_THROW(ValidateControlParameters(p), std::invalid_argument);
}
