#ifndef AMET_LIDAR_PERCEPTION__TYPES_HPP_
#define AMET_LIDAR_PERCEPTION__TYPES_HPP_

#include <cstdint>

namespace amet_lidar_perception
{

struct Point2D
{
  double x{0.0};
  double y{0.0};
};

struct TrackedObstacle
{
  int32_t id{0};
  double x{0.0};
  double y{0.0};
  double radius{0.0};
  double confidence{0.0};
};

struct TrackDebugState
{
  int32_t id{0};
  Point2D position;
  int hit_count{0};
  int miss_count{0};
  bool confirmed{false};
};

}  // namespace amet_lidar_perception

#endif  // AMET_LIDAR_PERCEPTION__TYPES_HPP_
