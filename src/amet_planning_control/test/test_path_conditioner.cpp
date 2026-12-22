#include <cmath>
#include <stdexcept>

#include "Planning/path_conditioner.hpp"
#include "gtest/gtest.h"

namespace
{
PlanningLane Lane(std::initializer_list<Point2D> points)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  lane.path = points;
  lane.heading_rad = 0.0;
  return lane;
}

PlanningLane Boundary(double y)
{
  return Lane({{0.0, y}, {0.3, y}, {0.6, y}, {0.9, y}, {1.2, y}});
}
}  // namespace

TEST(PathConditioner, StraightSixPointsBecomeTwentyOneVehicleAnchoredPoints)
{
  const PlanningLane input = Lane({
    {0.15, 0.02}, {0.30, 0.01}, {0.50, 0.0},
    {0.70, 0.0}, {0.95, 0.0}, {1.20, 0.0}});
  PathConditionReport report;
  const PlanningLane output = ConditionPath(
    input, Boundary(0.35), Boundary(-0.35), PlanningParameters{},
    PathConditionerParameters{}, report);
  ASSERT_TRUE(output.valid);
  ASSERT_EQ(output.path.size(), 21U);
  EXPECT_DOUBLE_EQ(output.path.front().x, 0.0);
  EXPECT_DOUBLE_EQ(output.path.front().y, 0.0);
  EXPECT_NEAR(output.path.back().x, 1.20, 1.0e-6);
  EXPECT_LT(report.maximum_curvature_m_inv, 1.80);
}

TEST(PathConditioner, OffsetPerceptionStillProducesAnEgoAnchoredJoiningPath)
{
  const PlanningLane input = Lane({
    {0.20, 0.15}, {0.35, 0.15}, {0.50, 0.15},
    {0.70, 0.15}, {0.95, 0.15}, {1.20, 0.15}});
  PathConditionReport report;
  const PlanningLane output = ConditionPath(
    input, Boundary(0.50), Boundary(-0.20), PlanningParameters{},
    PathConditionerParameters{}, report);

  ASSERT_TRUE(output.valid);
  ASSERT_EQ(output.path.size(), 21U);
  EXPECT_DOUBLE_EQ(output.path.front().x, 0.0);
  EXPECT_DOUBLE_EQ(output.path.front().y, 0.0);
  EXPECT_NEAR(output.path.back().y, 0.15, 1.0e-6);
  EXPECT_GT(output.path[output.path.size() / 2U].y, 0.02);
}

TEST(PathConditioner, PhysicallyImpossibleCornerIsRejected)
{
  const PlanningLane input = Lane({
    {0.15, 0.0}, {0.25, 0.05}, {0.30, 0.20},
    {0.30, 0.40}, {0.25, 0.60}, {0.15, 0.80}});
  PathConditionerParameters parameters;
  parameters.maximum_curvature_m_inv = 0.4;
  PathConditionReport report;
  const PlanningLane output = ConditionPath(
    input, PlanningLane{}, PlanningLane{}, PlanningParameters{}, parameters, report);
  EXPECT_FALSE(output.valid);
  EXPECT_EQ(report.status, PathConditionStatus::kCurvatureExceeded);
}

TEST(PathConditioner, RoadEnvelopeAllowsPartialVehicleOverlap)
{
  const PlanningLane input = Lane({
    {0.15, 0.27}, {0.30, 0.27}, {0.50, 0.27},
    {0.70, 0.27}, {0.95, 0.27}, {1.20, 0.27}});
  PathConditionerParameters parameters;
  // 이 테스트는 곡률이 아니라 footprint-envelope 판정 하나만 격리한다.
  parameters.maximum_curvature_m_inv = 100.0;
  PathConditionReport report;
  const PlanningLane output = ConditionPath(
    input, Boundary(0.35), Boundary(-0.35), PlanningParameters{},
    parameters, report);
  EXPECT_TRUE(output.valid);
  EXPECT_EQ(report.status, PathConditionStatus::kConditioned);
}

TEST(PathConditioner, RoadEnvelopeRejectsAPathThatFullyLeavesTheTrack)
{
  const PlanningLane input = Lane({
    {0.15, 0.55}, {0.30, 0.55}, {0.50, 0.55},
    {0.70, 0.55}, {0.95, 0.55}, {1.20, 0.55}});
  PathConditionerParameters parameters;
  parameters.maximum_curvature_m_inv = 100.0;
  PathConditionReport report;
  const PlanningLane output = ConditionPath(
    input, Boundary(0.35), Boundary(-0.35), PlanningParameters{},
    parameters, report);
  EXPECT_FALSE(output.valid);
  EXPECT_EQ(report.status, PathConditionStatus::kOutsideEnvelope);
}

TEST(PathConditioner, InvalidParametersAreRejected)
{
  PathConditionerParameters parameters;
  parameters.output_point_count = 2U;
  EXPECT_THROW(ValidatePathConditionerParameters(parameters), std::invalid_argument);
}
