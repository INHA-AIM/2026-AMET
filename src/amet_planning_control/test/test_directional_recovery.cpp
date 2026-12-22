#include "Planning/directional_recovery.hpp"

#include "gtest/gtest.h"

namespace
{
PlanningLane Lane(double y, std::size_t point_count = 3U)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  for (std::size_t index = 0U; index < point_count; ++index) {
    lane.path.push_back({0.15 + 0.10 * static_cast<double>(index), y});
  }
  return lane;
}

PerceivedTrackGeometry SparseTrack()
{
  PerceivedTrackGeometry track;
  track.track_center = Lane(0.10);
  track.left_lane_center = Lane(0.25);
  track.right_lane_center = Lane(-0.15);
  // 경계를 비우면 legacy 3선과 동일하게 envelope는 unknown으로 허용된다.
  return track;
}

TrackConditionReport ShortReport()
{
  TrackConditionReport report;
  report.track_center.status = PathConditionStatus::kInvalidInput;
  report.left_lane_center.status = PathConditionStatus::kInvalidInput;
  report.right_lane_center.status = PathConditionStatus::kInvalidInput;
  return report;
}
}  // namespace

TEST(DirectionalRecovery, UsesRequestedSparseRole)
{
  const auto track = SparseTrack();
  const auto report = ShortReport();
  const PlanningParameters planning;
  const ControlParameters control;
  const auto left = MakeSparseDirectionalRecovery(
    track, report, TrackPathRole::kLeftLaneCenter, {}, 0.0, 0.05, 0.10,
    planning, control);
  const auto right = MakeSparseDirectionalRecovery(
    track, report, TrackPathRole::kRightLaneCenter, {}, 0.0, 0.05, 0.10,
    planning, control);
  ASSERT_TRUE(left.valid());
  ASSERT_TRUE(right.valid());
  EXPECT_GT(left.steering_angle_rad, 0.0);
  EXPECT_LT(right.steering_angle_rad, 0.0);
}

TEST(DirectionalRecovery, NeverBypassesCurvatureOrEnvelopeRejection)
{
  const auto track = SparseTrack();
  auto report = ShortReport();
  report.track_center.status = PathConditionStatus::kCurvatureExceeded;
  EXPECT_FALSE(MakeSparseDirectionalRecovery(
    track, report, TrackPathRole::kTrackCenter, {}, 0.0, 0.05, 0.10,
    PlanningParameters{}, ControlParameters{}).valid());

  report.track_center.status = PathConditionStatus::kOutsideEnvelope;
  EXPECT_FALSE(MakeSparseDirectionalRecovery(
    track, report, TrackPathRole::kTrackCenter, {}, 0.0, 0.05, 0.10,
    PlanningParameters{}, ControlParameters{}).valid());
}

TEST(DirectionalRecovery, CurrentLidarCollisionRejectsTheSparseCue)
{
  const auto track = SparseTrack();
  const auto report = ShortReport();
  const Obstacle2D obstacle{1U, 0.20, 0.10, 0.14};
  EXPECT_FALSE(MakeSparseDirectionalRecovery(
    track, report, TrackPathRole::kTrackCenter, {obstacle}, 0.0, 0.05, 0.10,
    PlanningParameters{}, ControlParameters{}).valid());
}

TEST(DirectionalRecovery, EmergencyBoundaryRoleFallsBackToHeldSteering)
{
  EXPECT_FALSE(MakeSparseDirectionalRecovery(
    SparseTrack(), ShortReport(), TrackPathRole::kLeftEmergencyLimit,
    {}, 0.0, 0.05, 0.10, PlanningParameters{}, ControlParameters{}).valid());
}
