#ifndef AMET_PLANNING__COLLISION_CHECK__COLLISION_CHECK_HPP_
#define AMET_PLANNING__COLLISION_CHECK__COLLISION_CHECK_HPP_


struct Obstacle2D
{
  int id;
  double x;
  double y;
  double radius;
};

bool IsCollision(double path_x, double path_y, const Obstacle2D & obstacle);

#endif  // AMET_PLANNING__COLLISION_CHECK__COLLISION_CHECK_HPP_