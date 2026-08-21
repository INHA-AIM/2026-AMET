#include "CollisionCheck/collision_check.hpp"

const double EgoRadius = 0.17;
const double ObjectRadius = 0.05;
const double SafetyMargin = 0.02;

const double CollisionRadius = EgoRadius + ObjectRadius + SafetyMargin;
const double CollisionRadiusSquared = CollisionRadius * CollisionRadius;

bool IsCollision(double path_x, double path_y, const Obstacle2D & obstacle)
{
  double dx = path_x - obstacle.x;
  double dy = path_y - obstacle.y;

  return dx * dx + dy * dy <= CollisionRadiusSquared;
}