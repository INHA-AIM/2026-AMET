#include <cmath>
#include <limits>
#include <stdexcept>

#include "Control/control.hpp"
#include "gtest/gtest.h"

namespace
{

amet_control::ControlParameters TestParameters()
{
  amet_control::ControlParameters parameters;
  parameters.maximum_acceleration_mps2 = 10.0;
  parameters.maximum_deceleration_mps2 = 10.0;
  parameters.maximum_steering_rate_rps = 10.0;
  return parameters;
}

amet_control::PlanningLane StraightLane(double lateral_offset = 0.0)
{
  amet_control::PlanningLane lane;
  lane.valid = true;
  lane.frame_sequence = 1;
  lane.confidence = 0.99;
  lane.path = {
    {0.20, lateral_offset},
    {0.50, lateral_offset},
    {1.00, lateral_offset},
  };
  lane.heading_rad = 0.0;
  return lane;
}

}  // namespace

TEST(AdvancedStanley, StraightCenteredPathProducesStraightCommand)
{
  const auto command = amet_control::AdvancedStanleyControl(
    StraightLane(), 0.10, 0.10, 0.0, 0.1, TestParameters());

  ASSERT_TRUE(command.valid());
  EXPECT_NEAR(command.linear_velocity_mps, 0.10, 1.0e-9);
  EXPECT_NEAR(command.cross_track_error_m, 0.0, 1.0e-9);
  EXPECT_NEAR(command.steering_angle_rad, 0.0, 1.0e-9);
  EXPECT_NEAR(command.angular_velocity_rps, 0.0, 1.0e-9);
}

TEST(AdvancedStanley, PathSideDeterminesTurnDirection)
{
  const auto parameters = TestParameters();
  const auto left = amet_control::AdvancedStanleyControl(
    StraightLane(0.10), 0.10, 0.10, 0.0, 0.1, parameters);
  const auto right = amet_control::AdvancedStanleyControl(
    StraightLane(-0.10), 0.10, 0.10, 0.0, 0.1, parameters);

  ASSERT_TRUE(left.valid());
  ASSERT_TRUE(right.valid());
  EXPECT_GT(left.cross_track_error_m, 0.0);
  EXPECT_GT(left.angular_velocity_rps, 0.0);
  EXPECT_LT(right.cross_track_error_m, 0.0);
  EXPECT_LT(right.angular_velocity_rps, 0.0);
}

TEST(AdvancedStanley, GainDecreasesAsMeasuredSpeedIncreases)
{
  const auto parameters = TestParameters();
  const auto slow = amet_control::AdvancedStanleyControl(
    StraightLane(0.05), 0.0, 0.10, 0.0, 0.1, parameters);
  const auto fast = amet_control::AdvancedStanleyControl(
    StraightLane(0.05), 1.0, 0.10, 0.0, 0.1, parameters);

  ASSERT_TRUE(slow.valid());
  ASSERT_TRUE(fast.valid());
  EXPECT_NEAR(slow.stanley_gain, parameters.stanley_gain_low_speed, 1.0e-12);
  EXPECT_NEAR(fast.stanley_gain, parameters.stanley_gain_high_speed, 1.0e-12);
  EXPECT_GT(std::abs(slow.steering_angle_rad), std::abs(fast.steering_angle_rad));
}

TEST(AdvancedStanley, WheelbaseConvertsSteeringAngleToYawRate)
{
  auto lane = StraightLane();
  lane.heading_rad = 0.10;
  const auto parameters = TestParameters();
  const auto command = amet_control::AdvancedStanleyControl(
    lane, 0.10, 0.10, 0.0, 0.1, parameters);

  ASSERT_TRUE(command.valid());
  EXPECT_DOUBLE_EQ(parameters.wheelbase_m, 0.18);
  EXPECT_NEAR(
    command.angular_velocity_rps,
    command.linear_velocity_mps / 0.18 * std::tan(command.steering_angle_rad),
    1.0e-9);
}

TEST(AdvancedStanley, CornerReducesCommandedSpeed)
{
  auto lane = StraightLane();
  lane.has_corner = true;
  lane.distance_to_corner_m = 0.40;
  const auto parameters = TestParameters();
  const auto command = amet_control::AdvancedStanleyControl(
    lane, 0.10, 0.10, 0.0, 0.1, parameters);

  ASSERT_TRUE(command.valid());
  EXPECT_DOUBLE_EQ(command.linear_velocity_mps, parameters.corner_speed_mps);
  EXPECT_DOUBLE_EQ(
    command.lookahead_distance_m,
    parameters.corner_shortcut_lookahead_m);
  EXPECT_NEAR(
    command.stanley_gain,
    amet_control::InterpolateStanleyGain(
      0.10,
      parameters.gain_speed_min_mps,
      parameters.gain_speed_max_mps,
      parameters.stanley_gain_low_speed,
      parameters.stanley_gain_high_speed) *
    parameters.corner_shortcut_stanley_gain_scale,
    1.0e-12);
}

TEST(AdvancedStanley, LookaheadGrowsWithMeasuredSpeed)
{
  const auto parameters = TestParameters();
  const auto slow = amet_control::AdvancedStanleyControl(
    StraightLane(), 0.0, 0.10, 0.0, 0.1, parameters);
  const auto fast = amet_control::AdvancedStanleyControl(
    StraightLane(), 0.20, 0.10, 0.0, 0.1, parameters);

  ASSERT_TRUE(slow.valid());
  ASSERT_TRUE(fast.valid());
  EXPECT_DOUBLE_EQ(slow.lookahead_distance_m, parameters.lookahead_min_m);
  EXPECT_GT(fast.lookahead_distance_m, slow.lookahead_distance_m);
}

TEST(AdvancedStanley, CloseCornerShortcutAimsAtFarWaypoint)
{
  auto lane = StraightLane();
  lane.has_corner = true;
  lane.distance_to_corner_m = 0.03;
  lane.path = {
    {0.20, 0.0},
    {0.23, 0.0},
    {0.23, 0.30},
  };
  const auto parameters = TestParameters();
  const auto command = amet_control::AdvancedStanleyControl(
    lane, 0.10, 0.10, 0.0, 0.1, parameters);

  ASSERT_TRUE(command.valid());
  EXPECT_DOUBLE_EQ(command.lookahead_distance_m, parameters.corner_shortcut_lookahead_m);
  EXPECT_NEAR(command.target_point.x, 0.23, 1e-12);
  EXPECT_NEAR(command.target_point.y, 0.22, 1e-12);
  EXPECT_NEAR(
    command.heading_error_rad,
    std::atan2(command.target_point.y, command.target_point.x),
    1e-12);
  EXPECT_GT(command.heading_error_rad, 0.0);
  EXPECT_LT(command.heading_error_rad, amet_control::c_PI / 2.0);
}

TEST(AdvancedStanley, CornerShortcutCanBeDisabled)
{
  auto lane = StraightLane();
  lane.has_corner = true;
  lane.distance_to_corner_m = 0.03;
  lane.path = {
    {0.20, 0.0},
    {0.23, 0.0},
    {0.23, 0.30},
  };
  auto parameters = TestParameters();
  parameters.enable_corner_shortcut = false;
  const auto command = amet_control::AdvancedStanleyControl(
    lane, 0.10, 0.10, 0.0, 0.1, parameters);

  ASSERT_TRUE(command.valid());
  EXPECT_DOUBLE_EQ(command.lookahead_distance_m, parameters.corner_lookahead_m);
  EXPECT_NEAR(command.target_point.y, 0.03, 1e-12);
  EXPECT_NEAR(command.heading_error_rad, amet_control::c_PI / 2.0, 1e-12);
}

TEST(AdvancedStanley, SteeringRateIsLimited)
{
  auto lane = StraightLane(0.20);
  auto parameters = TestParameters();
  parameters.maximum_steering_rate_rps = 0.5;
  const auto command = amet_control::AdvancedStanleyControl(
    lane, 0.0, 0.0, 0.0, 0.1, parameters);

  ASSERT_TRUE(command.valid());
  EXPECT_NEAR(command.steering_angle_rad, 0.05, 1.0e-9);
}

TEST(AdvancedStanley, RealPlanningLaneSampleIsFiniteAndNearlyStraight)
{
  auto lane = StraightLane();
  lane.frame_sequence = 12959;
  lane.heading_rad = 0.0013684361474588513;
  lane.path = {
    {0.20674091577529907, 0.0006092163384892046},
    {0.3549073040485382, 0.000819755659904331},
    {0.7105066776275635, 0.0013250499032437801},
    {1.0661060810089111, 0.0018303442047908902},
    {1.6587716341018677, 0.0026725013740360737},
  };
  const auto command = amet_control::AdvancedStanleyControl(
    lane, 0.10, 0.10, 0.0, 0.1, TestParameters());

  ASSERT_TRUE(command.valid());
  EXPECT_GT(command.angular_velocity_rps, 0.0);
  EXPECT_LT(command.angular_velocity_rps, 0.01);
}

TEST(AdvancedStanley, UnsafeInputsProduceStop)
{
  const auto parameters = TestParameters();
  auto lane = StraightLane();
  lane.valid = false;
  EXPECT_FALSE(amet_control::AdvancedStanleyControl(
      lane, 0.1, 0.1, 0.0, 0.1, parameters).valid());

  lane = StraightLane();
  lane.confidence = 0.1;
  EXPECT_FALSE(amet_control::AdvancedStanleyControl(
      lane, 0.1, 0.1, 0.0, 0.1, parameters).valid());

  lane = StraightLane();
  lane.path[0].x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(amet_control::AdvancedStanleyControl(
      lane, 0.1, 0.1, 0.0, 0.1, parameters).valid());

  lane = StraightLane();
  lane.path = {{-1.0, 0.0}, {-0.2, 0.0}};
  EXPECT_FALSE(amet_control::AdvancedStanleyControl(
      lane, 0.1, 0.1, 0.0, 0.1, parameters).valid());
}

TEST(AdvancedStanley, InvalidWheelbaseIsRejected)
{
  auto parameters = TestParameters();
  parameters.wheelbase_m = 0.0;
  EXPECT_THROW(amet_control::ValidateControlParameters(parameters), std::invalid_argument);
}

TEST(AdvancedStanley, InvalidCornerShortcutGainScaleIsRejected)
{
  auto parameters = TestParameters();
  parameters.corner_shortcut_stanley_gain_scale = 1.01;
  EXPECT_THROW(amet_control::ValidateControlParameters(parameters), std::invalid_argument);
}
