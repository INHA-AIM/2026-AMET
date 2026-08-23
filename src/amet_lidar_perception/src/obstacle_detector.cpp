#include "amet_lidar_perception/obstacle_detector.hpp"

#include <cmath>

#include "amet_lidar_perception/geometry.hpp"

namespace amet_lidar_perception
{

std::vector<std::vector<Point2D>> FilterObstacleCandidates(
  const std::vector<std::vector<Point2D>> & clusters,
  double diameter_min, double diameter_max, std::size_t min_cluster_points)
{
  std::vector<std::vector<Point2D>> candidates;
  for (const auto & cluster : clusters) {
    if (cluster.size() < min_cluster_points) {
      continue;
    }
    const double width = ClusterWidth(cluster);
    if (width >= diameter_min && width <= diameter_max) {
      candidates.push_back(cluster);
    }
  }
  return candidates;
}

std::vector<std::vector<Point2D>> FilterCandidatesByCenterRange(
  const std::vector<std::vector<Point2D>> & candidates,
  const Point2D & lidar_origin, double physical_radius,
  double max_center_range)
{
  std::vector<std::vector<Point2D>> in_range;
  for (const auto & candidate : candidates) {
    const auto center = EstimateClusterCenter(candidate, lidar_origin, physical_radius);
    const double distance = std::hypot(
      center.x - lidar_origin.x, center.y - lidar_origin.y);
    if (distance <= max_center_range) {
      in_range.push_back(candidate);
    }
  }
  return in_range;
}

std::vector<DetectedObstacle> DetectObstacles(
  const std::vector<std::vector<Point2D>> & clusters,
  const Point2D & lidar_origin, double physical_radius, double safety_radius,
  double diameter_min, double diameter_max, std::size_t min_cluster_points,
  double max_center_range)
{
  const auto width_candidates = FilterObstacleCandidates(
    clusters, diameter_min, diameter_max, min_cluster_points);
  const auto candidates = FilterCandidatesByCenterRange(
    width_candidates, lidar_origin, physical_radius, max_center_range);
  std::vector<DetectedObstacle> obstacles;
  obstacles.reserve(candidates.size());
  for (const auto & candidate : candidates) {
    const auto center = EstimateClusterCenter(candidate, lidar_origin, physical_radius);
    obstacles.push_back(DetectedObstacle{center.x, center.y, safety_radius});
  }
  return obstacles;
}

}  // namespace amet_lidar_perception
