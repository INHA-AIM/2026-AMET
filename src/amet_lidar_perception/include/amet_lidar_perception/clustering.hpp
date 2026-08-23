#ifndef AMET_LIDAR_PERCEPTION__CLUSTERING_HPP_
#define AMET_LIDAR_PERCEPTION__CLUSTERING_HPP_

#include <cstddef>
#include <vector>

namespace amet_lidar_perception
{

std::vector<std::vector<std::size_t>> BreakpointClustering(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double range_threshold, double min_valid_range, double max_valid_range);

}  // namespace amet_lidar_perception

#endif  // AMET_LIDAR_PERCEPTION__CLUSTERING_HPP_
