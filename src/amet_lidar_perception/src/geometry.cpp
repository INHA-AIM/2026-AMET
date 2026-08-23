#include "amet_lidar_perception/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace amet_lidar_perception
{

Point2D PolarToCartesian(
  double angle_rad, double range_m, double lidar_x_offset,
  double lidar_y_offset, double lidar_yaw_offset)
{
  const double base_angle = angle_rad + lidar_yaw_offset;
  return Point2D{
    lidar_x_offset + range_m * std::cos(base_angle),
    lidar_y_offset + range_m * std::sin(base_angle)};
}

double ClusterWidth(const std::vector<Point2D> & points)
{
  double maximum_squared = 0.0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    for (std::size_t j = i + 1; j < points.size(); ++j) {
      const double dx = points[i].x - points[j].x;
      const double dy = points[i].y - points[j].y;
      maximum_squared = std::max(maximum_squared, dx * dx + dy * dy);
    }
  }
  return std::sqrt(maximum_squared);
}

Point2D EstimateClusterCenter(
  const std::vector<Point2D> & points, const Point2D & lidar_origin,
  double physical_cone_radius)
{
  if (points.empty()) {
    throw std::invalid_argument("cannot estimate the center of an empty cluster");
  }
  if (!std::isfinite(physical_cone_radius) || physical_cone_radius < 0.0) {
    throw std::invalid_argument("physical cone radius must be finite and non-negative");
  }

  const Point2D * nearest = &points.front();
  double nearest_squared = std::numeric_limits<double>::infinity();
  for (const auto & point : points) {
    const double dx = point.x - lidar_origin.x;
    const double dy = point.y - lidar_origin.y;
    const double distance_squared = dx * dx + dy * dy;
    if (distance_squared < nearest_squared) {
      nearest = &point;
      nearest_squared = distance_squared;
    }
  }

  if (nearest_squared <= std::numeric_limits<double>::epsilon()) {
    return *nearest;
  }
  const double inverse_distance = 1.0 / std::sqrt(nearest_squared);
  return Point2D{
    nearest->x + (nearest->x - lidar_origin.x) * inverse_distance * physical_cone_radius,
    nearest->y + (nearest->y - lidar_origin.y) * inverse_distance * physical_cone_radius};
}

}  // namespace amet_lidar_perception
