#ifndef AMET_LIDAR_PERCEPTION__OBSTACLE_DETECTOR_HPP_
#define AMET_LIDAR_PERCEPTION__OBSTACLE_DETECTOR_HPP_

#include <cstddef>
#include <vector>

#include "amet_lidar_perception/types.hpp"

namespace amet_lidar_perception
{

std::vector<std::vector<Point2D>> FilterObstacleCandidates(
  const std::vector<std::vector<Point2D>> & clusters,
  double diameter_min, double diameter_max, std::size_t min_cluster_points);

std::vector<DetectedObstacle> DetectObstacles(
  const std::vector<std::vector<Point2D>> & clusters,
  const Point2D & lidar_origin, double physical_radius, double safety_radius,
  double diameter_min, double diameter_max, std::size_t min_cluster_points);

}  // namespace amet_lidar_perception

#endif  // AMET_LIDAR_PERCEPTION__OBSTACLE_DETECTOR_HPP_
