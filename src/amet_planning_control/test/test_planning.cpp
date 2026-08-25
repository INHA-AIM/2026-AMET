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




















