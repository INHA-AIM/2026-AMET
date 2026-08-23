#ifndef AMET_LIDAR_PERCEPTION__GEOMETRY_HPP_
#define AMET_LIDAR_PERCEPTION__GEOMETRY_HPP_

#include <vector>

#include "amet_lidar_perception/types.hpp"

namespace amet_lidar_perception
{

Point2D PolarToCartesian(
  double angle_rad, double range_m, double lidar_x_offset,
  double lidar_y_offset, double lidar_yaw_offset);

double ClusterWidth(const std::vector<Point2D> & points);

Point2D EstimateClusterCenter(
  const std::vector<Point2D> & points, const Point2D & lidar_origin,
  double physical_cone_radius);

}  // namespace amet_lidar_perception

#endif  // AMET_LIDAR_PERCEPTION__GEOMETRY_HPP_
