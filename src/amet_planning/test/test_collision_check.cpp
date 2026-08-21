#include <gtest/gtest.h>

#include "CollisionCheck/collision_check.hpp"

TEST(CollisionCheck, DetectsCollision)
{
  const amet_planning::Obstacle2D obstacle{1, 0.0, 0.0};

  EXPECT_TRUE(amet_planning::IsCollision(0.10, 0.0, obstacle));
}

TEST(CollisionCheck, DetectsSafePoint)
{
  const amet_planning::Obstacle2D obstacle{1, 0.0, 0.0};

  EXPECT_FALSE(amet_planning::IsCollision(1.0, 0.0, obstacle));
}

TEST(CollisionCheck, IncludesBoundary)
{
  const amet_planning::Obstacle2D obstacle{1, 0.0, 0.0};

  EXPECT_TRUE(amet_planning::IsCollision(0.24, 0.0, obstacle));
}