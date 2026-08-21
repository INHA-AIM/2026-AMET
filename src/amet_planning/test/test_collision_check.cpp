#include <gtest/gtest.h>

#include "CollisionCheck/collision_check.hpp"

TEST(CollisionCheck, DetectsCollision)
{
  const Obstacle2D obstacle{1, 0.0, 0.0};

  EXPECT_TRUE(IsCollision(0.10, 0.0, obstacle));
}

TEST(CollisionCheck, DetectsSafePoint)
{
  const Obstacle2D obstacle{1, 0.0, 0.0};

  EXPECT_FALSE(IsCollision(1.0, 0.0, obstacle));
}

TEST(CollisionCheck, IncludesBoundary)
{
  const Obstacle2D obstacle{1, 0.0, 0.0};

  EXPECT_TRUE(IsCollision(0.24, 0.0, obstacle));
}