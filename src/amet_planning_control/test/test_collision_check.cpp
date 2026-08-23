#include "CollisionCheck/collision_check.hpp"

#include "gtest/gtest.h"

namespace
{
constexpr double kLidarObstacleRadius = 0.22;
}

TEST(CollisionCheck, DetectsObstacleAtVehicleCenter)
{
  const Obstacle2D obstacle{0U, 0.0, 0.0, kLidarObstacleRadius};
  EXPECT_TRUE(IsCollision(obstacle));
}

TEST(CollisionCheck, IncludesCombinedRadiusBoundary)
{
  // EgoRadius 0.17 + obstacle radius 0.22 = 0.39m
  const Obstacle2D obstacle{0U, 0.39, 0.0, kLidarObstacleRadius};
  EXPECT_TRUE(IsCollision(obstacle));
}

TEST(CollisionCheck, RejectsObstacleOutsideCombinedRadius)
{
  const Obstacle2D obstacle{0U, 0.391, 0.0, kLidarObstacleRadius};
  EXPECT_FALSE(IsCollision(obstacle));
}

TEST(CollisionCheck, UsesTwoDimensionalBaseLinkDistance)
{
  const Obstacle2D front_left{
    0U, 0.20, 0.20, kLidarObstacleRadius};
  const Obstacle2D rear_right{
    1U, -0.20, -0.20, kLidarObstacleRadius};
  const Obstacle2D outside_diagonal{
    2U, 0.32, -0.32, kLidarObstacleRadius};

  EXPECT_TRUE(IsCollision(front_left));
  EXPECT_TRUE(IsCollision(rear_right));
  EXPECT_FALSE(IsCollision(outside_diagonal));
}

TEST(CollisionCheck, TreatsLoggedDistantLidarObstacleAsSafe)
{
  // 실제 라이다 로그에서 확인한 base_link 기준 좌표
  const Obstacle2D obstacle{
    2U, 2.022, -0.258, kLidarObstacleRadius};

  EXPECT_FALSE(IsCollision(obstacle));
}
