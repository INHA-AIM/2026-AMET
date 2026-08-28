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

TEST(Planning, BoundaryItselfIsNotAValidVehicleCentrePath)
{
  const auto lanes = LaneGeometry();
  EXPECT_FALSE(IsTrackPathInsideEnvelope(
    lanes.left_track_boundary, lanes.left_track_boundary, lanes.right_track_boundary,
    PlanningParameters{}));
}



















