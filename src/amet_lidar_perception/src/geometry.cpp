#include "amet_lidar_perception/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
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

std::vector<float> FilterRangesByRectangle(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double lidar_x_offset, double lidar_y_offset, double lidar_yaw_offset,
  double roi_x_min, double roi_x_max, double roi_y_half_width)
{
  std::vector<float> filtered(ranges.size());
  for (std::size_t index = 0; index < ranges.size(); ++index) {
    const float range = ranges[index];
    if (!std::isfinite(range)) {
      filtered[index] = range;
      continue;
    }
    const double angle = angle_min + static_cast<double>(index) * angle_increment;
    const Point2D point = PolarToCartesian(
      angle, static_cast<double>(range), lidar_x_offset, lidar_y_offset, lidar_yaw_offset);
    const bool inside_roi = point.x >= roi_x_min && point.x <= roi_x_max &&
      std::abs(point.y) <= roi_y_half_width;
    filtered[index] = inside_roi ? range : std::numeric_limits<float>::quiet_NaN();
  }
  return filtered;
}

std::vector<float> FilterRangesByCompositeRoi(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double lidar_x_offset, double lidar_y_offset, double lidar_yaw_offset,
  double near_radius, double near_x_min,
  double forward_x_min, double forward_x_max, double forward_y_half_width)
{
  std::vector<float> filtered(ranges.size());
  const double near_radius_squared = near_radius * near_radius;
  for (std::size_t index = 0; index < ranges.size(); ++index) {
    const float range = ranges[index];
    if (!std::isfinite(range)) {
      filtered[index] = range;
      continue;
    }
    const double angle = angle_min + static_cast<double>(index) * angle_increment;
    const Point2D point = PolarToCartesian(
      angle, static_cast<double>(range), lidar_x_offset, lidar_y_offset, lidar_yaw_offset);
    const bool inside_near = point.x >= near_x_min &&
      point.x * point.x + point.y * point.y <= near_radius_squared;
    const bool inside_forward = point.x >= forward_x_min && point.x <= forward_x_max &&
      std::abs(point.y) <= forward_y_half_width;
    filtered[index] = inside_near || inside_forward ?
      range : std::numeric_limits<float>::quiet_NaN();
  }
  return filtered;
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
