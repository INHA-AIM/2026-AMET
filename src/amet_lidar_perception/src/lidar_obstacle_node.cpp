#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "amet_lidar_perception/clustering.hpp"
#include "amet_lidar_perception/geometry.hpp"
#include "amet_lidar_perception/obstacle_tracker.hpp"
#include "amet_msgs/msg/obstacle.hpp"
#include "amet_msgs/msg/obstacle_array.hpp"
#include "builtin_interfaces/msg/duration.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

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
    publish_debug_markers_ = declare_parameter<bool>("publish_debug_markers", true);
    debug_show_stale_tracks_ = declare_parameter<bool>("debug_show_stale_tracks", false);
    debug_marker_lifetime_sec_ = declare_parameter<double>("debug_marker_lifetime_sec", 0.25);
    const auto debug_topic = declare_parameter<std::string>(
      "debug_markers_topic", "/lidar/debug_markers");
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
    if (publish_debug_markers_) {
      debug_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(debug_topic, 10);
    }
    subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      std::bind(&LidarObstacleNode::OnScan, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "lidar obstacle detector ready: scan=%s output=%s debug=%s frame=base_link",
      scan_topic.c_str(), output_topic.c_str(),
      publish_debug_markers_ ? debug_topic.c_str() : "disabled");
  }

private:
  void ValidateParameters() const
  {
    const bool finite = std::isfinite(range_threshold_) && std::isfinite(min_valid_range_) &&
      std::isfinite(max_valid_range_) && std::isfinite(cone_diameter_min_) &&
      std::isfinite(cone_diameter_max_) && std::isfinite(physical_cone_radius_) &&
      std::isfinite(obstacle_radius_) && std::isfinite(association_distance_) &&
      std::isfinite(miss_timeout_sec_) && std::isfinite(lidar_x_offset_) &&
      std::isfinite(lidar_y_offset_) && std::isfinite(lidar_yaw_offset_) &&
      std::isfinite(debug_marker_lifetime_sec_);
    if (!finite || range_threshold_ <= 0.0 || min_valid_range_ < 0.0 ||
      max_valid_range_ <= min_valid_range_ || cone_diameter_min_ < 0.0 ||
      cone_diameter_max_ < cone_diameter_min_ || physical_cone_radius_ <= 0.0 ||
      obstacle_radius_ < physical_cone_radius_ || association_distance_ <= 0.0 ||
      confirm_hit_count_ < 1 || miss_timeout_sec_ <= 0.0 || debug_marker_lifetime_sec_ <= 0.0)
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
    if (publish_debug_markers_) {
      PublishDebugMarkers(scan->header.stamp, clusters, candidates, detections);
    }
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

  visualization_msgs::msg::Marker BaseMarker(
    const builtin_interfaces::msg::Time & stamp, const std::string & marker_namespace,
    int id, int type) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = stamp;
    marker.header.frame_id = "base_link";
    marker.ns = marker_namespace;
    marker.id = id;
    marker.type = type;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    const auto lifetime_nanoseconds = static_cast<int64_t>(debug_marker_lifetime_sec_ * 1e9);
    marker.lifetime.sec = static_cast<int32_t>(lifetime_nanoseconds / 1000000000LL);
    marker.lifetime.nanosec = static_cast<uint32_t>(lifetime_nanoseconds % 1000000000LL);
    return marker;
  }

  void PublishDebugMarkers(
    const builtin_interfaces::msg::Time & stamp,
    const std::vector<std::vector<Point2D>> & clusters,
    const std::vector<std::vector<Point2D>> & candidates,
    const std::vector<Point2D> & detections)
  {
    visualization_msgs::msg::MarkerArray message;
    auto clear = BaseMarker(stamp, "clear", 0, visualization_msgs::msg::Marker::POINTS);
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    message.markers.push_back(clear);

    int marker_id = 0;
    for (const auto & cluster : clusters) {
      auto marker = BaseMarker(
        stamp, "01_all_clusters", marker_id++, visualization_msgs::msg::Marker::POINTS);
      marker.scale.x = 0.025;
      marker.scale.y = 0.025;
      marker.color.r = 0.15F;
      marker.color.g = 0.55F;
      marker.color.b = 1.0F;
      marker.color.a = 0.75F;
      for (const auto & point : cluster) {
        geometry_msgs::msg::Point visual_point;
        visual_point.x = point.x;
        visual_point.y = point.y;
        visual_point.z = 0.02;
        marker.points.push_back(visual_point);
      }
      message.markers.push_back(std::move(marker));
    }

    marker_id = 0;
    for (const auto & candidate : candidates) {
      auto points = BaseMarker(
        stamp, "02_width_pass", marker_id, visualization_msgs::msg::Marker::POINTS);
      points.scale.x = 0.045;
      points.scale.y = 0.045;
      points.color.r = 1.0F;
      points.color.g = 0.8F;
      points.color.b = 0.0F;
      points.color.a = 1.0F;
      Point2D mean;
      for (const auto & point : candidate) {
        geometry_msgs::msg::Point visual_point;
        visual_point.x = point.x;
        visual_point.y = point.y;
        visual_point.z = 0.04;
        points.points.push_back(visual_point);
        mean.x += point.x;
        mean.y += point.y;
      }
      mean.x /= static_cast<double>(candidate.size());
      mean.y /= static_cast<double>(candidate.size());
      message.markers.push_back(std::move(points));

      auto label = BaseMarker(
        stamp, "03_cluster_width", marker_id, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
      label.pose.position.x = mean.x;
      label.pose.position.y = mean.y;
      label.pose.position.z = 0.15;
      label.scale.z = 0.10;
      label.color.r = 1.0F;
      label.color.g = 0.8F;
      label.color.a = 1.0F;
      std::ostringstream width;
      width.precision(2);
      width << std::fixed << "w=" << ClusterWidth(candidate) << "m";
      label.text = width.str();
      message.markers.push_back(std::move(label));
      ++marker_id;
    }

    marker_id = 0;
    for (const auto & detection : detections) {
      auto marker = BaseMarker(
        stamp, "04_estimated_centers", marker_id++, visualization_msgs::msg::Marker::SPHERE);
      marker.pose.position.x = detection.x;
      marker.pose.position.y = detection.y;
      marker.pose.position.z = 0.06;
      marker.scale.x = 0.08;
      marker.scale.y = 0.08;
      marker.scale.z = 0.08;
      marker.color.r = 1.0F;
      marker.color.g = 0.35F;
      marker.color.a = 1.0F;
      message.markers.push_back(std::move(marker));
    }

    for (const auto & track : tracker_->DebugTracks()) {
      if (!debug_show_stale_tracks_ && track.miss_count > 0) {
        continue;
      }
      auto area = BaseMarker(
        stamp, "05_track_safety_area", track.id, visualization_msgs::msg::Marker::CYLINDER);
      area.pose.position.x = track.position.x;
      area.pose.position.y = track.position.y;
      area.pose.position.z = 0.01;
      area.scale.x = obstacle_radius_ * 2.0;
      area.scale.y = obstacle_radius_ * 2.0;
      area.scale.z = 0.02;
      area.color.r = 1.0F;
      area.color.g = track.confirmed ? 0.05F : 0.75F;
      area.color.b = 0.0F;
      area.color.a = track.confirmed ? 0.35F : 0.20F;
      message.markers.push_back(std::move(area));

      auto label = BaseMarker(
        stamp, "06_track_labels", track.id, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
      label.pose.position.x = track.position.x;
      label.pose.position.y = track.position.y;
      label.pose.position.z = 0.22;
      label.scale.z = 0.12;
      label.color.r = 1.0F;
      label.color.g = 1.0F;
      label.color.b = 1.0F;
      label.color.a = 1.0F;
      label.text = "id=" + std::to_string(track.id) + " hit=" +
        std::to_string(track.hit_count) + " miss=" + std::to_string(track.miss_count) +
        (track.confirmed ? " CONFIRMED" : " pending");
      message.markers.push_back(std::move(label));
    }
    debug_publisher_->publish(message);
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
  bool publish_debug_markers_{true};
  bool debug_show_stale_tracks_{false};
  double debug_marker_lifetime_sec_{0.25};
  std::unique_ptr<ObstacleTracker> tracker_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  rclcpp::Publisher<amet_msgs::msg::ObstacleArray>::SharedPtr publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug_publisher_;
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
