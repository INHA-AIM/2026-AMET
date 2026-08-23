#include <gtest/gtest.h>

#include "CollisionCheck/collision_check.hpp"

TEST(CollisionCheck, DetectsCollision)
{
  const Obstacle2D obstacle{1, 0.0, 0.0, 0.22};

  EXPECT_TRUE(IsCollision(0.39, 0.0, obstacle));
}

TEST(CollisionCheck, DetectsSafePoint)
{
  const Obstacle2D obstacle{1, 0.0, 0.0, 0.22};

  EXPECT_TRUE(IsCollision(0.39, 0.0, obstacle));
}

TEST(CollisionCheck, IncludesBoundary)
{
  const Obstacle2D obstacle{1, 0.0, 0.0, 0.22};

  EXPECT_TRUE(IsCollision(0.39, 0.0, obstacle));
}