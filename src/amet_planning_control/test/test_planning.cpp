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

PerceivedLaneGeometry LaneGeometry()
{
  PerceivedLaneGeometry lanes;
  lanes.yellow = StraightLane(0.0);
  lanes.white_left = StraightLane(0.35);
  lanes.white_line1 = StraightLane(0.175);
  lanes.white_center = StraightLane(0.0);
  lanes.white_line2 = StraightLane(-0.175);
  lanes.white_right = StraightLane(-0.35);
  return lanes;
}
}

TEST(Planning, CandidateCountMustBeOdd)
{
  PlanningParameters p; p.candidate_path_count = 8;
  EXPECT_THROW(ValidatePlanningParameters(p), std::invalid_argument);
}

TEST(Planning, UsableReferenceLaneRequiresFinitePath)
{
  PlanningLane lane = StraightReference();
  EXPECT_TRUE(IsUsableReferenceLane(lane));
  lane.path[0].x = std::nan("");
  EXPECT_FALSE(IsUsableReferenceLane(lane));
}

TEST(Planning, ReferenceInsideWhiteBoundariesAcceptsCentredLane)
{
  const auto lanes = LaneGeometry();
  EXPECT_TRUE(IsReferenceInsideWhiteBoundaries(lanes.yellow, lanes.white_left, lanes.white_right));
}

TEST(Planning, ReferenceInsideWhiteBoundariesRejectsLaneOutsideBoth)
{
  const auto lanes = LaneGeometry();
  const auto outside = StraightLane(0.60);
  EXPECT_FALSE(IsReferenceInsideWhiteBoundaries(outside, lanes.white_left, lanes.white_right));
}

TEST(Planning, MeanAbsoluteLateralOffsetAveragesTheOffset)
{
  const auto lane = StraightLane(0.20);
  EXPECT_NEAR(MeanAbsoluteLateralOffset(lane.path), 0.20, 1.0e-9);
}
