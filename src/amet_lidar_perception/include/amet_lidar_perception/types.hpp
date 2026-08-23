#ifndef AMET_LIDAR_PERCEPTION__TYPES_HPP_
#define AMET_LIDAR_PERCEPTION__TYPES_HPP_

namespace amet_lidar_perception
{

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

struct DetectedObstacle
{
  double x{0.0};
  double y{0.0};
  double radius{0.0};
};

}  // namespace amet_lidar_perception

#endif  // AMET_LIDAR_PERCEPTION__TYPES_HPP_
