#ifndef AMET_LIDAR_PERCEPTION__GEOMETRY_HPP_
#define AMET_LIDAR_PERCEPTION__GEOMETRY_HPP_

#include <vector>

#include "amet_lidar_perception/types.hpp"

namespace amet_lidar_perception
{

Point2D PolarToCartesian(
  double angle_rad, double range_m, double lidar_x_offset,
  double lidar_y_offset, double lidar_yaw_offset);

// Returns ranges with any reading outside the base_link-frame ROI rectangle
// replaced by NaN, so BreakpointClustering (which already skips non-finite
// ranges) never groups a point that falls outside the box into a cluster.
std::vector<float> FilterRangesByRectangle(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double lidar_x_offset, double lidar_y_offset, double lidar_yaw_offset,
  double roi_x_min, double roi_x_max, double roi_y_half_width);

// Keep points in the union of a clipped near-field disk and a forward box.
// The disk sees cones beside the vehicle and until near_x_min behind it; the
// box preserves the complete planning horizon without admitting the far rear.
std::vector<float> FilterRangesByCompositeRoi(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double lidar_x_offset, double lidar_y_offset, double lidar_yaw_offset,
  double near_radius, double near_x_min,
  double forward_x_min, double forward_x_max, double forward_y_half_width);

double ClusterWidth(const std::vector<Point2D> & points);

Point2D EstimateClusterCenter(
  const std::vector<Point2D> & points, const Point2D & lidar_origin,
  double physical_cone_radius);

}  // namespace amet_lidar_perception

#endif  // AMET_LIDAR_PERCEPTION__GEOMETRY_HPP_
