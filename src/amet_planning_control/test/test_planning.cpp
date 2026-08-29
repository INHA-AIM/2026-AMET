#include <cmath>
#include <stdexcept>
#include "CollisionCheck/collision_check.hpp"
#include "Planning/planning.hpp"
#include "gtest/gtest.h"
namespace
{
PlanningLane StraightReference() {PlanningLane l; l.valid = true; l.confidence = 1.0; l.path = {{0.2, 0.0}, {0.6, 0.0}, {1.0, 0.0}}; return l;}
PlanningLane StraightLane(double y)
{
  PlanningLane lane = StraightReference();
  for (auto & point : lane.path) point.y = y;
  return lane;
}

PerceivedTrackGeometry LaneGeometry()
{
  PerceivedTrackGeometry lanes;
  lanes.track_center = StraightLane(0.0);
  lanes.left_track_boundary = StraightLane(0.35);
  lanes.left_lane_center = StraightLane(0.175);
  lanes.right_lane_center = StraightLane(-0.175);
  lanes.right_track_boundary = StraightLane(-0.35);
  return lanes;
}
}



TEST(Planning, NegativeRoadEdgeMarginIsRejected)
{
  PlanningParameters p; p.road_edge_margin_m = -0.01;
  EXPECT_THROW(ValidatePlanningParameters(p), std::invalid_argument);
}

TEST(Planning, TrackCentreFitsInsideStraightBoundaries)
{
  const auto lanes = LaneGeometry();
  EXPECT_TRUE(IsTrackPathInsideEnvelope(
    lanes.track_center, lanes.left_track_boundary, lanes.right_track_boundary,
    PlanningParameters{}));
}

TEST(Planning, BoundaryPathIsAllowedWhileVehicleStillOverlapsTrack)
{
  const auto lanes = LaneGeometry();
  EXPECT_TRUE(IsTrackPathInsideEnvelope(
    lanes.left_track_boundary, lanes.left_track_boundary, lanes.right_track_boundary,
    PlanningParameters{}));
}

TEST(Planning, FullyDetachedVehicleIsRejected)
{
  const auto lanes = LaneGeometry();
  EXPECT_FALSE(IsTrackPathInsideEnvelope(
    StraightLane(0.47), lanes.left_track_boundary, lanes.right_track_boundary,
    PlanningParameters{}));
}

TEST(Planning, BoundaryCrossSectionUsesSpatialProjectionNotArrayRatio)
{
  PlanningLane left = StraightLane(0.35);
  PlanningLane right = StraightLane(-0.35);
  // 같은 직선이지만 경계 표본은 앞쪽에 몰려 있다. 배열 index 비율로 비교하면
  // 21점 경로와 잘못 대응되지만 공간 투영은 중앙 경로를 안정적으로 허용한다.
  left.path = {{0.2, 0.35}, {0.25, 0.35}, {0.3, 0.35}, {0.9, 0.35}, {1.2, 0.35}};
  right.path = {{0.2, -0.35}, {0.25, -0.35}, {0.3, -0.35}, {0.9, -0.35}, {1.2, -0.35}};
  PlanningLane candidate = StraightLane(0.0);
  candidate.path.clear();
  for (int index = 0; index <= 20; ++index) {
    candidate.path.push_back({0.06 * index, 0.0});
  }
  EXPECT_TRUE(IsTrackPathInsideEnvelope(candidate, left, right, PlanningParameters{}));
}
