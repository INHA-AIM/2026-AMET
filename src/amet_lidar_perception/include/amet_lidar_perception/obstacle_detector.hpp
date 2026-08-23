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

std::vector<std::vector<Point2D>> FilterCandidatesByCenterRange(
  const std::vector<std::vector<Point2D>> & candidates,
  const Point2D & lidar_origin, double physical_radius,
  double max_center_range);

std::vector<DetectedObstacle> DetectObstacles(
  const std::vector<std::vector<Point2D>> & clusters,
  const Point2D & lidar_origin, double physical_radius, double safety_radius,
  double diameter_min, double diameter_max, std::size_t min_cluster_points,
  double max_center_range);

struct HeldObstacle
{
  double x{0.0};
  double y{0.0};
  double radius{0.0};
  int frames_since_seen{0};
};

// Not tracking: no id, no re-identification across frames. Greedy nearest-match
// only delays removal of a still-real obstacle that briefly failed detection;
// a brand new detection is never delayed.
std::vector<HeldObstacle> UpdateHold(
  const std::vector<HeldObstacle> & recent_obstacles,
  const std::vector<DetectedObstacle> & current_detections,
  double match_distance, int hold_frames);

std::vector<DetectedObstacle> HoldResultToTuples(
  const std::vector<HeldObstacle> & held_obstacles);

}  // namespace amet_lidar_perception

#endif  // AMET_LIDAR_PERCEPTION__OBSTACLE_DETECTOR_HPP_
