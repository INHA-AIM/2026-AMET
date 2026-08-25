#include "amet_lidar_perception/obstacle_detector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "amet_lidar_perception/geometry.hpp"

namespace amet_lidar_perception
{
namespace
{

double MinimumDistance(
  const std::vector<Point2D> & first, const std::vector<Point2D> & second)
{
  double minimum_squared = std::numeric_limits<double>::infinity();
  for (const auto & a : first) {
    for (const auto & b : second) {
      const double dx = a.x - b.x;
      const double dy = a.y - b.y;
      minimum_squared = std::min(minimum_squared, dx * dx + dy * dy);
    }
  }
  return std::sqrt(minimum_squared);
}

std::vector<std::vector<Point2D>> RejectFragmentedWalls(
  const std::vector<std::vector<Point2D>> & candidates,
  double diameter_max, double gap_max, std::size_t minimum_fragment_count)
{
  if (gap_max <= 0.0 || candidates.size() < minimum_fragment_count) {
    return candidates;
  }

  std::vector<bool> visited(candidates.size(), false);
  std::vector<bool> rejected(candidates.size(), false);
  for (std::size_t start = 0; start < candidates.size(); ++start) {
    if (visited[start]) {
      continue;
    }
    std::vector<std::size_t> component{start};
    visited[start] = true;
    for (std::size_t cursor = 0; cursor < component.size(); ++cursor) {
      const std::size_t current = component[cursor];
      for (std::size_t other = 0; other < candidates.size(); ++other) {
        if (!visited[other] && MinimumDistance(candidates[current], candidates[other]) <= gap_max) {
          visited[other] = true;
          component.push_back(other);
        }
      }
    }

    if (component.size() < minimum_fragment_count) {
      continue;
    }
    std::vector<Point2D> combined;
    for (const std::size_t index : component) {
      combined.insert(combined.end(), candidates[index].begin(), candidates[index].end());
    }
    if (ClusterWidth(combined) > diameter_max) {
      for (const std::size_t index : component) {
        rejected[index] = true;
      }
    }
  }

  std::vector<std::vector<Point2D>> filtered;
  filtered.reserve(candidates.size());
  for (std::size_t index = 0; index < candidates.size(); ++index) {
    if (!rejected[index]) {
      filtered.push_back(candidates[index]);
    }
  }
  return filtered;
}

}  // namespace

std::vector<std::vector<Point2D>> FilterObstacleCandidates(
  const std::vector<std::vector<Point2D>> & clusters,
  double diameter_min, double diameter_max, std::size_t min_cluster_points,
  std::size_t max_cluster_points, double wall_fragment_gap_max,
  std::size_t wall_fragment_min_count)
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
  return RejectFragmentedWalls(
    candidates, diameter_max, wall_fragment_gap_max, wall_fragment_min_count);
}

std::vector<DetectedObstacle> DetectObstacles(
  const std::vector<std::vector<Point2D>> & clusters,
  const Point2D & lidar_origin, double physical_radius, double safety_radius,
  double diameter_min, double diameter_max, std::size_t min_cluster_points,
  std::size_t max_cluster_points, double wall_fragment_gap_max,
  std::size_t wall_fragment_min_count)
{
  const auto candidates = FilterObstacleCandidates(
    clusters, diameter_min, diameter_max, min_cluster_points, max_cluster_points,
    wall_fragment_gap_max, wall_fragment_min_count);
  std::vector<DetectedObstacle> obstacles;
  obstacles.reserve(candidates.size());
  for (const auto & candidate : candidates) {
    const auto center = EstimateClusterCenter(candidate, lidar_origin, physical_radius);
    obstacles.push_back(DetectedObstacle{center.x, center.y, safety_radius});
  }
  return obstacles;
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
