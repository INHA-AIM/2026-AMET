#include "amet_lidar_perception/obstacle_detector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "amet_lidar_perception/geometry.hpp"

namespace amet_lidar_perception
{

std::vector<std::vector<Point2D>> FilterObstacleCandidates(
  const std::vector<std::vector<Point2D>> & clusters,
  double diameter_min, double diameter_max, std::size_t min_cluster_points,
  std::size_t max_cluster_points)
{
  std::vector<std::vector<Point2D>> candidates;
  for (const auto & cluster : clusters) {
    if (cluster.size() < min_cluster_points || cluster.size() > max_cluster_points) {
      continue;
    }
    const double width = ClusterWidth(cluster);
    if (width >= diameter_min && width <= diameter_max) {
      candidates.push_back(cluster);
    }
  }
  return candidates;
}

std::vector<DetectedObstacle> DetectObstacles(
  const std::vector<std::vector<Point2D>> & clusters,
  const Point2D & lidar_origin, double physical_radius, double safety_radius,
  double diameter_min, double diameter_max, std::size_t min_cluster_points,
  std::size_t max_cluster_points)
{
  const auto candidates = FilterObstacleCandidates(
    clusters, diameter_min, diameter_max, min_cluster_points, max_cluster_points);
  std::vector<DetectedObstacle> obstacles;
  obstacles.reserve(candidates.size());
  for (const auto & candidate : candidates) {
    const auto center = EstimateClusterCenter(candidate, lidar_origin, physical_radius);
    obstacles.push_back(DetectedObstacle{center.x, center.y, safety_radius});
  }
  return obstacles;
}

std::vector<DetectedObstacle> FilterByCameraConfirmation(
  const std::vector<DetectedObstacle> & lidar_obstacles,
  const std::vector<DetectedObstacle> & camera_obstacles,
  double match_distance)
{
  std::vector<bool> camera_used(camera_obstacles.size(), false);
  std::vector<DetectedObstacle> confirmed;
  confirmed.reserve(std::min(lidar_obstacles.size(), camera_obstacles.size()));

  for (const auto & lidar : lidar_obstacles) {
    std::size_t best_index = camera_obstacles.size();
    double best_distance = match_distance;
    for (std::size_t i = 0; i < camera_obstacles.size(); ++i) {
      if (camera_used[i]) {
        continue;
      }
      const double distance = std::hypot(
        lidar.x - camera_obstacles[i].x, lidar.y - camera_obstacles[i].y);
      if (distance <= best_distance) {
        best_distance = distance;
        best_index = i;
      }
    }
    if (best_index < camera_obstacles.size()) {
      camera_used[best_index] = true;
      confirmed.push_back(lidar);
    }
  }
  return confirmed;
}

std::vector<HeldObstacle> UpdateHold(
  const std::vector<HeldObstacle> & recent_obstacles,
  const std::vector<DetectedObstacle> & current_detections,
  double match_distance, int hold_frames)
{
  std::vector<bool> detection_used(current_detections.size(), false);
  std::vector<HeldObstacle> updated;
  updated.reserve(recent_obstacles.size() + current_detections.size());

  for (const auto & held : recent_obstacles) {
    int best_index = -1;
    double best_distance = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < current_detections.size(); ++i) {
      if (detection_used[i]) {
        continue;
      }
      const double distance = std::hypot(
        current_detections[i].x - held.x, current_detections[i].y - held.y);
      if (distance <= match_distance && distance < best_distance) {
        best_distance = distance;
        best_index = static_cast<int>(i);
      }
    }
    if (best_index >= 0) {
      detection_used[static_cast<std::size_t>(best_index)] = true;
      const auto & matched = current_detections[static_cast<std::size_t>(best_index)];
      updated.push_back(HeldObstacle{matched.x, matched.y, matched.radius, 0});
    } else {
      const int frames_since_seen = held.frames_since_seen + 1;
      if (frames_since_seen <= hold_frames) {
        updated.push_back(HeldObstacle{held.x, held.y, held.radius, frames_since_seen});
      }
    }
  }

  for (std::size_t i = 0; i < current_detections.size(); ++i) {
    if (!detection_used[i]) {
      const auto & detection = current_detections[i];
      updated.push_back(HeldObstacle{detection.x, detection.y, detection.radius, 0});
    }
  }
  return updated;
}

std::vector<DetectedObstacle> HoldResultToTuples(
  const std::vector<HeldObstacle> & held_obstacles)
{
  std::vector<DetectedObstacle> result;
  result.reserve(held_obstacles.size());
  for (const auto & held : held_obstacles) {
    result.push_back(DetectedObstacle{held.x, held.y, held.radius});
  }
  return result;
}

}  // namespace amet_lidar_perception
