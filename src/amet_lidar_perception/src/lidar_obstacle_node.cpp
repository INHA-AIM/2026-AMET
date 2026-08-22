#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "amet_lidar_perception/clustering.hpp"
#include "amet_lidar_perception/geometry.hpp"
#include "amet_lidar_perception/obstacle_tracker.hpp"
#include "amet_msgs/msg/obstacle.hpp"
#include "amet_msgs/msg/obstacle_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace amet_lidar_perception
{

class LidarObstacleNode final : public rclcpp::Node
{
public:
  LidarObstacleNode()
  : Node("lidar_obstacle_detector")
  {
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "/scan");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/obstacles");
    range_threshold_ = declare_parameter<double>("range_threshold", 0.10);
    min_valid_range_ = declare_parameter<double>("min_valid_range", 0.10);
    max_valid_range_ = declare_parameter<double>("max_valid_range", 5.00);
    cone_diameter_min_ = declare_parameter<double>("cone_diameter_min", 0.10);
    cone_diameter_max_ = declare_parameter<double>("cone_diameter_max", 0.40);
    physical_cone_radius_ = declare_parameter<double>("physical_cone_radius", 0.12);
    obstacle_radius_ = declare_parameter<double>("obstacle_radius", 0.22);
    association_distance_ = declare_parameter<double>("association_distance", 0.30);
    confirm_hit_count_ = declare_parameter<int>("confirm_hit_count", 3);
    miss_timeout_sec_ = declare_parameter<double>("miss_timeout_sec", 1.00);
    lidar_x_offset_ = declare_parameter<double>("lidar_x_offset", 0.0);
    lidar_y_offset_ = declare_parameter<double>("lidar_y_offset", 0.0);
    lidar_yaw_offset_ = declare_parameter<double>("lidar_yaw_offset", 0.0);

    ValidateParameters();
    tracker_ = std::make_unique<ObstacleTracker>(
      association_distance_, confirm_hit_count_, miss_timeout_sec_, obstacle_radius_);
    publisher_ = create_publisher<amet_msgs::msg::ObstacleArray>(
      output_topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      std::bind(&LidarObstacleNode::OnScan, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "lidar cone detector ready: scan=%s output=%s frame=base_link",
      scan_topic.c_str(), output_topic.c_str());
  }

private:
  void ValidateParameters() const
  {
    const bool finite = std::isfinite(range_threshold_) && std::isfinite(min_valid_range_) &&
      std::isfinite(max_valid_range_) && std::isfinite(cone_diameter_min_) &&
      std::isfinite(cone_diameter_max_) && std::isfinite(physical_cone_radius_) &&
      std::isfinite(obstacle_radius_) && std::isfinite(association_distance_) &&
      std::isfinite(miss_timeout_sec_) && std::isfinite(lidar_x_offset_) &&
      std::isfinite(lidar_y_offset_) && std::isfinite(lidar_yaw_offset_);
    if (!finite || range_threshold_ <= 0.0 || min_valid_range_ < 0.0 ||
      max_valid_range_ <= min_valid_range_ || cone_diameter_min_ < 0.0 ||
      cone_diameter_max_ < cone_diameter_min_ || physical_cone_radius_ <= 0.0 ||
      obstacle_radius_ < physical_cone_radius_ || association_distance_ <= 0.0 ||
      confirm_hit_count_ < 1 || miss_timeout_sec_ <= 0.0)
    {
      throw std::invalid_argument("invalid lidar obstacle detector parameters");
    }
  }

  void OnScan(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
  {
    if (scan->ranges.empty() || !std::isfinite(scan->angle_min) ||
      !std::isfinite(scan->angle_increment) || scan->angle_increment == 0.0F)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "received an invalid or empty LaserScan");
      return;
    }

    const auto cluster_indices = BreakpointClustering(
      scan->ranges, scan->angle_min, scan->angle_increment, range_threshold_,
      std::max(min_valid_range_, static_cast<double>(scan->range_min)),
      std::min(max_valid_range_, static_cast<double>(scan->range_max)));
    std::vector<std::vector<Point2D>> clusters;
    clusters.reserve(cluster_indices.size());
    for (const auto & indices : cluster_indices) {
      std::vector<Point2D> points;
      points.reserve(indices.size());
      for (const std::size_t index : indices) {
        const double angle = scan->angle_min + static_cast<double>(index) * scan->angle_increment;
        points.push_back(PolarToCartesian(
          angle, scan->ranges[index], lidar_x_offset_, lidar_y_offset_, lidar_yaw_offset_));
      }
      clusters.push_back(std::move(points));
    }

    const auto candidates = FilterConeCandidates(
      clusters, cone_diameter_min_, cone_diameter_max_);
    const Point2D lidar_origin{lidar_x_offset_, lidar_y_offset_};
    std::vector<Point2D> detections;
    detections.reserve(candidates.size());
    for (const auto & candidate : candidates) {
      detections.push_back(EstimateClusterCenter(candidate, lidar_origin, physical_cone_radius_));
    }

    const double stamp_sec = static_cast<double>(scan->header.stamp.sec) +
      static_cast<double>(scan->header.stamp.nanosec) * 1e-9;
    const auto tracked = tracker_->Update(detections, stamp_sec);
    amet_msgs::msg::ObstacleArray output;
    output.header.stamp = scan->header.stamp;
    output.header.frame_id = "base_link";
    output.obstacles.reserve(tracked.size());
    for (const auto & item : tracked) {
      amet_msgs::msg::Obstacle obstacle;
      obstacle.id = item.id;
      obstacle.x = static_cast<float>(item.x);
      obstacle.y = static_cast<float>(item.y);
      obstacle.radius = static_cast<float>(item.radius);
      obstacle.confidence = static_cast<float>(item.confidence);
      output.obstacles.push_back(obstacle);
    }
    publisher_->publish(output);
  }

  double range_threshold_{0.10};
  double min_valid_range_{0.10};
  double max_valid_range_{5.00};
  double cone_diameter_min_{0.10};
  double cone_diameter_max_{0.40};
  double physical_cone_radius_{0.12};
  double obstacle_radius_{0.22};
  double association_distance_{0.30};
  int confirm_hit_count_{3};
  double miss_timeout_sec_{1.00};
  double lidar_x_offset_{0.0};
  double lidar_y_offset_{0.0};
  double lidar_yaw_offset_{0.0};
  std::unique_ptr<ObstacleTracker> tracker_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  rclcpp::Publisher<amet_msgs::msg::ObstacleArray>::SharedPtr publisher_;
};

}  // namespace amet_lidar_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<amet_lidar_perception::LidarObstacleNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("lidar_obstacle_detector"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
