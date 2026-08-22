#include "amet_lidar_perception/clustering.hpp"

#include <algorithm>
#include <cmath>

#include "amet_lidar_perception/geometry.hpp"

namespace amet_lidar_perception
{
namespace
{

bool IsValidRange(float range, double minimum, double maximum)
{
  return std::isfinite(range) && range >= minimum && range <= maximum;
}

}  // namespace

std::vector<std::vector<std::size_t>> BreakpointClustering(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double range_threshold, double min_valid_range, double max_valid_range)
{
  (void)angle_min;
  std::vector<std::vector<std::size_t>> clusters;
  std::vector<std::size_t> current;

  for (std::size_t index = 0; index < ranges.size(); ++index) {
    if (!IsValidRange(ranges[index], min_valid_range, max_valid_range)) {
      if (!current.empty()) {
        clusters.push_back(std::move(current));
        current.clear();
      }
      continue;
    }
    if (!current.empty()) {
      const float previous = ranges[current.back()];
      if (std::abs(static_cast<double>(ranges[index] - previous)) > range_threshold) {
        clusters.push_back(std::move(current));
        current.clear();
      }
    }
    current.push_back(index);
  }
  if (!current.empty()) {
    clusters.push_back(std::move(current));
  }

  if (clusters.size() >= 2U && !ranges.empty()) {
    constexpr double kFullScanTolerance = 0.05;
    const double covered_angle = std::abs(angle_increment) * static_cast<double>(ranges.size());
    constexpr double kTwoPi = 6.28318530717958647692;
    const bool full_scan = std::abs(covered_angle - kTwoPi) <= kFullScanTolerance;
    const auto & first = clusters.front();
    const auto & last = clusters.back();
    const bool touches_boundaries = first.front() == 0U && last.back() == ranges.size() - 1U;
    if (full_scan && touches_boundaries &&
      std::abs(static_cast<double>(ranges[first.front()] - ranges[last.back()])) <= range_threshold)
    {
      std::vector<std::size_t> merged = last;
      merged.insert(merged.end(), first.begin(), first.end());
      clusters.front() = std::move(merged);
      clusters.pop_back();
    }
  }
  return clusters;
}

std::vector<std::vector<Point2D>> FilterConeCandidates(
  const std::vector<std::vector<Point2D>> & clusters,
  double cone_diameter_min, double cone_diameter_max)
{
  std::vector<std::vector<Point2D>> candidates;
  for (const auto & cluster : clusters) {
    const double width = ClusterWidth(cluster);
    if (width >= cone_diameter_min && width <= cone_diameter_max) {
      candidates.push_back(cluster);
    }
  }
  return candidates;
}

}  // namespace amet_lidar_perception
