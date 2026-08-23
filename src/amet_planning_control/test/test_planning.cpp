#include <stdexcept>
#include "CollisionCheck/collision_check.hpp"
#include "Planning/planning.hpp"
#include "gtest/gtest.h"
namespace
{
PlanningLane StraightReference() {PlanningLane l; l.valid = true; l.confidence = 1.0; l.path = {{0.2, 0.0}, {0.6, 0.0}, {1.0, 0.0}}; return l;}
}

TEST(Planning, ChoosesCenterPathWhenItIsSafe)
{
  const auto r = PlanLocalPath(StraightReference(), {}, PlanningParameters{});
  ASSERT_TRUE(r.valid()); EXPECT_DOUBLE_EQ(r.selected_lateral_offset_m, 0.0);
}
TEST(Planning, RejectsEveryPathWhenObstacleCoversLattice)
{
  const Obstacle2D o{0U, 0.5, 0.0, 1.0};
  const auto r = PlanLocalPath(StraightReference(), {o}, PlanningParameters{});
  EXPECT_FALSE(r.valid()); EXPECT_EQ(r.status, PlanningStatus::kNoSafePath);
}
TEST(Planning, CandidateCountMustBeOdd)
{
  PlanningParameters p; p.candidate_path_count = 8;
  EXPECT_THROW(ValidatePlanningParameters(p), std::invalid_argument);
}
