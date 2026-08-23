#include "CollisionCheck/collision_check.hpp"

constexpr double EgoRadius = 0.17;


bool IsCollision(const Obstacle2D & obstacle)
{
  constexpr double vehicle_x = 0.0;
  constexpr double vehicle_y = 0.0;

  const double dx = vehicle_x - obstacle.x;
  const double dy = vehicle_y - obstacle.y;
  const double collision_radius = EgoRadius + obstacle.radius;

  return dx * dx + dy * dy
      <= collision_radius * collision_radius;
}
