#include "CollisionCheck/collision_check.hpp"

constexpr double EgoRadius = 0.17;


bool IsCollision(double path_x, double path_y, const Obstacle2D & obstacle)
{
  const double dx = path_x - obstacle.x;
  const double dy = path_y - obstacle.y;
  const double collision_radius = EgoRadius + obstacle.radius;

  return dx * dx + dy * dy <= collision_radius * collision_radius;
}
