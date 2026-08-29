#include <cmath>
#include <vector>

#include "Planning/avoidance_latch.hpp"
#include "Planning/corner_inside_blender.hpp"
#include "Planning/path_conditioner.hpp"
#include "gtest/gtest.h"

namespace
{

PathConditionerParameters Conditioner();
PlanningParameters Planning();

PlanningLane ArcLane(double signed_offset, double turn_sign)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  constexpr double radius = 1.5;
  for (std::size_t index = 0U; index < 6U; ++index) {
    const double angle = 0.7 * static_cast<double>(index) / 5.0;
    const double centre_x = radius * std::sin(angle);
    const double centre_y = turn_sign * radius * (1.0 - std::cos(angle));
    const double normal_x = -std::sin(angle);
    const double normal_y = turn_sign * std::cos(angle);
    lane.path.push_back({
      centre_x + signed_offset * normal_x,
      centre_y + signed_offset * normal_y});
  }
  return lane;
}

PerceivedTrackGeometry CurvedTrack(double turn_sign)
{
  PerceivedTrackGeometry raw;
  raw.track_center = ArcLane(0.0, turn_sign);
  raw.left_lane_center = ArcLane(+0.16, turn_sign);
  raw.right_lane_center = ArcLane(-0.16, turn_sign);
  raw.left_track_boundary = ArcLane(+0.35, turn_sign);
  raw.right_track_boundary = ArcLane(-0.35, turn_sign);
  TrackConditionReport report;
  return ConditionTrackPaths(raw, Planning(), Conditioner(), report);
}

PlanningLane StraightLane(double offset)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  lane.path = {{0.20, offset}, {0.35, offset}, {0.50, offset},
    {0.70, offset}, {0.95, offset}, {1.20, offset}};
  return lane;
}

PerceivedTrackGeometry StraightTrack()
{
  PerceivedTrackGeometry raw;
  raw.track_center = StraightLane(0.0);
  raw.left_lane_center = StraightLane(+0.16);
  raw.right_lane_center = StraightLane(-0.16);
  raw.left_track_boundary = StraightLane(+0.35);
  raw.right_track_boundary = StraightLane(-0.35);
  TrackConditionReport report;
  return ConditionTrackPaths(raw, Planning(), Conditioner(), report);
}

PathConditionerParameters Conditioner()
{
  PathConditionerParameters p;
  p.maximum_curvature_m_inv = 1.8;
  return p;
}

PlanningParameters Planning()
{
  PlanningParameters p;
  p.minimum_track_overlap_m = 0.0;
  return p;
}

void ExpectSamePath(const PlanningLane & first, const PlanningLane & second)
{
  ASSERT_EQ(first.path.size(), second.path.size());
  for (std::size_t index = 0U; index < first.path.size(); ++index) {
    EXPECT_DOUBLE_EQ(first.path[index].x, second.path[index].x);
    EXPECT_DOUBLE_EQ(first.path[index].y, second.path[index].y);
  }
}

}  // namespace

TEST(CornerInsideBlend, LeftAndRightTurnsChooseTheirInsideLane)
{
  for (const double sign : {-1.0, 1.0}) {
    const auto track = CurvedTrack(sign);
    CornerInsideBlendReport report;
    const auto output = BlendCornerInsidePath(
      track, track.track_center, TrackPathRole::kTrackCenter, false, {},
      Planning(), Conditioner(), CornerInsideBlendParameters{}, report);
    ASSERT_TRUE(output.valid);
    ASSERT_TRUE(report.requested);
    ASSERT_TRUE(report.applied)
      << "condition=" << static_cast<int>(report.condition_status)
      << " peak_ratio=" << report.peak_blend_ratio;
    EXPECT_EQ(report.turn_sign, sign > 0.0 ? 1 : -1);
    EXPECT_GT(report.peak_blend_ratio, 0.0);
    const auto & inside = sign > 0.0 ? track.left_lane_center : track.right_lane_center;
    const auto & outside = sign > 0.0 ? track.right_lane_center : track.left_lane_center;
    const auto & end = output.path.back();
    EXPECT_LT(
      std::hypot(end.x - inside.path.back().x, end.y - inside.path.back().y),
      std::hypot(end.x - outside.path.back().x, end.y - outside.path.back().y));
    EXPECT_DOUBLE_EQ(output.path.front().x, 0.0);
    EXPECT_DOUBLE_EQ(output.path.front().y, 0.0);
  }
}

TEST(CornerInsideBlend, AvoidanceAlwaysHasPriority)
{
  const auto track = CurvedTrack(1.0);
  CornerInsideBlendReport report;
  const auto output = BlendCornerInsidePath(
    track, track.track_center, TrackPathRole::kTrackCenter, true, {},
    Planning(), Conditioner(), CornerInsideBlendParameters{}, report);
  EXPECT_FALSE(report.requested);
  EXPECT_FALSE(report.applied);
  ExpectSamePath(output, track.track_center);
}

TEST(CornerInsideBlend, StraightRoadNeverRequestsOrMovesThePath)
{
  const auto track = StraightTrack();
  CornerInsideBlendReport report;
  const auto output = BlendCornerInsidePath(
    track, track.track_center, TrackPathRole::kTrackCenter, false, {},
    Planning(), Conditioner(), CornerInsideBlendParameters{}, report);
  EXPECT_FALSE(report.requested);
  EXPECT_FALSE(report.applied);
  EXPECT_EQ(report.turn_sign, 0);
  ExpectSamePath(output, track.track_center);
}

TEST(CornerInsideBlend, ObstacleCanOnlyReduceOrRejectShortcut)
{
  const auto track = CurvedTrack(1.0);
  const Obstacle2D obstacle{1U,
    track.left_lane_center.path[14U].x,
    track.left_lane_center.path[14U].y, 0.14};
  CornerInsideBlendReport report;
  const auto output = BlendCornerInsidePath(
    track, track.track_center, TrackPathRole::kTrackCenter, false, {obstacle},
    Planning(), Conditioner(), CornerInsideBlendParameters{}, report);
  EXPECT_TRUE(report.requested);
  if (report.applied) {
    EXPECT_LT(report.peak_blend_ratio, 1.0);
    EXPECT_TRUE(IsSweptVehiclePathClear(output.path, {obstacle}, Planning()));
  } else {
    ExpectSamePath(output, track.track_center);
  }
}

TEST(CornerInsideBlend, InvalidParametersAreRejected)
{
  CornerInsideBlendParameters p;
  p.maximum_inside_ratio = 1.1;
  EXPECT_THROW(ValidateCornerInsideBlendParameters(p), std::invalid_argument);
}
