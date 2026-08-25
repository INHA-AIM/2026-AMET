#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "Corridor/corridor.hpp"

namespace
{
std::vector<CorridorSample> StraightCorridor(float64 half_width = 0.40)
{
  return {
    {{0.20, 0.0}, half_width, half_width},
    {{0.35, 0.0}, half_width, half_width},
    {{0.50, 0.0}, half_width, half_width},
    {{0.70, 0.0}, half_width, half_width},
    {{0.95, 0.0}, half_width, half_width},
    {{1.20, 0.0}, half_width, half_width},
  };
}
}  // namespace

TEST(Corridor, SpeedDependentDetectionRangeGrowsAndClamps)
{
  CorridorParameters parameters;
  EXPECT_DOUBLE_EQ(SpeedDependentObstacleRange(0.0, parameters), 0.45);
  EXPECT_GT(SpeedDependentObstacleRange(0.4, parameters),
    SpeedDependentObstacleRange(0.1, parameters));
  EXPECT_DOUBLE_EQ(SpeedDependentObstacleRange(10.0, parameters), 1.30);
}

TEST(Corridor, StraightBezierRespectsBoundaryAndCurvature)
{
  CorridorParameters parameters;
  const auto result = FitCorridorBezier(
    StraightCorridor(), 6U, 0.0, {}, 1.0, parameters);

  ASSERT_TRUE(result.valid) << CorridorPlanStatusMessage(result.status);
  ASSERT_EQ(result.path.size(), 21U);
  EXPECT_NEAR(result.path.front().x, 0.0, 1.0e-9);
  EXPECT_NEAR(result.path.back().x, 1.20, 1.0e-9);
  EXPECT_NEAR(result.path.back().y, 0.0, 1.0e-9);
  EXPECT_LT(result.maximum_curvature_m_inv, 1.0e-6);
}

TEST(Corridor, NarrowRoadIsHardRejectedByFootprintMargin)
{
  CorridorParameters parameters;
  const auto plan = PlanRoadCorridor(
    StraightCorridor(0.18), {}, 0.2, 0.0, 0, parameters);

  EXPECT_FALSE(plan.valid());
}

TEST(Corridor, LidarObstacleSelectsSafeLateralCandidate)
{
  CorridorParameters parameters;
  parameters.potential_field_weight = 0.01;
  const std::vector<Obstacle2D> obstacles{{0U, 1.15, 0.0, 0.0}};

  const auto plan = PlanRoadCorridor(
    StraightCorridor(), obstacles, 0.6, 0.0, 0, parameters);

  ASSERT_TRUE(plan.valid()) << CorridorPlanStatusMessage(plan.status);
  EXPECT_GT(std::abs(plan.selected.terminal_offset_m), 0.1);
  EXPECT_EQ(plan.candidates.size(), 5U);
}

TEST(Corridor, DirectionLatchForbidsOppositeCandidates)
{
  CorridorParameters parameters;
  const auto plan = PlanRoadCorridor(
    StraightCorridor(), {}, 0.2, 0.10, 1, parameters);

  ASSERT_TRUE(plan.valid());
  for (const auto & candidate : plan.candidates) {
    if (candidate.terminal_offset_m < -1.0e-4) {
      EXPECT_FALSE(candidate.valid);
    }
  }
}

TEST(Corridor, SurfaceControllerUsesTargetBearingWithLimits)
{
  CorridorParameters parameters;
  const auto command = SurfaceTargetControl(
    {0.4, 0.2}, 0.0, 0.0, 0.05, parameters);

  ASSERT_TRUE(command.valid());
  EXPECT_GT(command.steering_angle_rad, 0.0);
  EXPECT_LE(command.steering_angle_rad, parameters.maximum_steering_angle_rad);
  EXPECT_LE(std::abs(command.angular_velocity_rps), parameters.maximum_yaw_rate_rps);
}

TEST(Corridor, PurePursuitUsesAdaptiveLookaheadAndDegradedSpeedCap)
{
  CorridorParameters parameters;
  auto candidate = FitCorridorBezier(
    StraightCorridor(), 6U, 0.10, {}, 1.0, parameters);
  ASSERT_TRUE(candidate.valid);

  const auto command = AdaptivePurePursuit(
    candidate, 0.3, parameters.degraded_maximum_speed_mps,
    0.0, 0.05, true, parameters);

  ASSERT_TRUE(command.valid());
  EXPECT_NEAR(command.lookahead_distance_m, 0.385, 1.0e-9);
  EXPECT_GT(command.steering_angle_rad, 0.0);
  EXPECT_LE(command.linear_velocity_mps, parameters.degraded_maximum_speed_mps);
}
