#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "amet_lidar_perception/clustering.hpp"
#include "amet_lidar_perception/geometry.hpp"
#include "amet_lidar_perception/obstacle_detector.hpp"
#include "amet_msgs/msg/obstacle.hpp"
#include "amet_msgs/msg/obstacle_array.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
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
    debug_marker_lifetime_sec_ = declare_parameter<double>("debug_marker_lifetime_sec", 0.25);
    const auto debug_topic = declare_parameter<std::string>(
      "debug_markers_topic", "/lidar/debug_markers");
    range_threshold_ = declare_parameter<double>("range_threshold", 0.10);
    min_valid_range_ = declare_parameter<double>("min_valid_range", 0.10);
    max_valid_range_ = declare_parameter<double>("max_valid_range", 5.00);
    near_roi_radius_ = declare_parameter<double>("near_roi_radius", 0.70);
    near_roi_x_min_ = declare_parameter<double>("near_roi_x_min", -0.20);
    roi_x_min_ = declare_parameter<double>("roi_x_min", 0.0);
    roi_x_max_ = declare_parameter<double>("roi_x_max", 1.40);
    roi_y_half_width_ = declare_parameter<double>("roi_y_half_width", 0.90);
    obstacle_diameter_min_ = declare_parameter<double>("cone_diameter_min", 0.10);
    obstacle_diameter_max_ = declare_parameter<double>("cone_diameter_max", 0.40);
    min_cluster_points_ = declare_parameter<int>("min_cluster_points", 3);
    max_cluster_points_ = declare_parameter<int>("max_cluster_points", 100);
    physical_obstacle_radius_ = declare_parameter<double>("physical_cone_radius", 0.06);
    safety_radius_ = declare_parameter<double>("obstacle_radius", 0.14);
    lidar_x_offset_ = declare_parameter<double>("lidar_x_offset", 0.0);
    lidar_y_offset_ = declare_parameter<double>("lidar_y_offset", 0.0);
    lidar_yaw_offset_ = declare_parameter<double>("lidar_yaw_offset", 0.0);
    hold_match_distance_ = declare_parameter<double>("hold_match_distance", 0.30);
    hold_frames_ = declare_parameter<int>("hold_frames", 1);
    require_camera_confirmation_ = declare_parameter<bool>(
      "require_camera_confirmation", false);
    const auto camera_obstacle_topic = declare_parameter<std::string>(
      "camera_obstacle_topic", "/amet_detector/camera_obstacles");
    camera_match_distance_ = declare_parameter<double>("camera_match_distance", 0.50);
    camera_max_age_sec_ = declare_parameter<double>("camera_max_age_sec", 0.25);

    ValidateParameters();
    publisher_ = create_publisher<amet_msgs::msg::ObstacleArray>(
      output_topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    if (publish_debug_markers_) {
      debug_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(debug_topic, 10);
    }
    // road_sem_node의 ~/latency와 같은 목적 — 실증 중 연산량이 어디서 느려지는지
    // bag 하나로 파이프라인 전체를 비교하려고 같은 이름 규약을 쓴다. 매 콜백을
    // 재는 순수 추가 코드라 기존 판정/발행 로직에는 영향이 없다.
    latency_publisher_ = create_publisher<std_msgs::msg::String>("~/latency", 5);
    latency_report_started_at_ = std::chrono::steady_clock::now();
    subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      std::bind(&LidarObstacleNode::OnScan, this, std::placeholders::_1));
    if (require_camera_confirmation_) {
      camera_subscription_ = create_subscription<amet_msgs::msg::ObstacleArray>(
        camera_obstacle_topic, rclcpp::QoS(rclcpp::KeepLast(5)).reliable(),
        [this](const amet_msgs::msg::ObstacleArray::ConstSharedPtr message) {
          latest_camera_obstacles_ = message;
        });
    }

    RCLCPP_INFO(
      get_logger(), "lidar obstacle detector ready: scan=%s output=%s debug=%s "
      "roi=(near r<=%.2f x>=%.2f OR forward x=[%.2f,%.2f] |y|<=%.2f) "
      "(hold_frames=%d, camera_confirmation=%s, no id, no re-identification)",
      scan_topic.c_str(), output_topic.c_str(),
      publish_debug_markers_ ? debug_topic.c_str() : "disabled",
      near_roi_radius_, near_roi_x_min_, roi_x_min_, roi_x_max_, roi_y_half_width_, hold_frames_,
      require_camera_confirmation_ ? "enabled" : "disabled");
  }

private:
  void ValidateParameters() const
  {
    const bool finite = std::isfinite(range_threshold_) && std::isfinite(min_valid_range_) &&
      std::isfinite(max_valid_range_) && std::isfinite(obstacle_diameter_min_) &&
      std::isfinite(near_roi_radius_) && std::isfinite(near_roi_x_min_) &&
      std::isfinite(roi_x_min_) && std::isfinite(roi_x_max_) &&
      std::isfinite(roi_y_half_width_) &&
      std::isfinite(obstacle_diameter_max_) && std::isfinite(physical_obstacle_radius_) &&
      std::isfinite(safety_radius_) && std::isfinite(lidar_x_offset_) &&
      std::isfinite(lidar_y_offset_) && std::isfinite(lidar_yaw_offset_) &&
      std::isfinite(debug_marker_lifetime_sec_) && std::isfinite(hold_match_distance_);
    if (!finite || range_threshold_ <= 0.0 || min_valid_range_ < 0.0 ||
      max_valid_range_ <= min_valid_range_ || near_roi_radius_ <= 0.0 ||
      near_roi_x_min_ > 0.0 || near_roi_x_min_ < -near_roi_radius_ ||
      roi_x_max_ <= roi_x_min_ ||
      roi_y_half_width_ <= 0.0 ||
      obstacle_diameter_min_ < 0.0 ||
      obstacle_diameter_max_ < obstacle_diameter_min_ || min_cluster_points_ < 1 ||
      max_cluster_points_ < min_cluster_points_ ||
      physical_obstacle_radius_ <= 0.0 || safety_radius_ < physical_obstacle_radius_ ||
      debug_marker_lifetime_sec_ <= 0.0 || hold_match_distance_ <= 0.0 || hold_frames_ < 0 ||
      !std::isfinite(camera_match_distance_) || camera_match_distance_ <= 0.0 ||
      !std::isfinite(camera_max_age_sec_) || camera_max_age_sec_ <= 0.0)
    {
      throw std::invalid_argument("invalid lidar obstacle detector parameters");
    }
  }

  void OnScan(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
  {
    const auto callback_started_at = std::chrono::steady_clock::now();
    OnScanTimed(scan);
    const auto callback_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - callback_started_at).count();
    callback_ms_samples_.push_back(callback_ms);
    ReportLatencyIfDue();
  }

  void OnScanTimed(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
  {
    if (scan->ranges.empty() || !std::isfinite(scan->angle_min) ||
      !std::isfinite(scan->angle_increment) || scan->angle_increment == 0.0F)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "received an invalid or empty LaserScan");
      return;
    }

    const auto roi_ranges = FilterRangesByCompositeRoi(
      scan->ranges, scan->angle_min, scan->angle_increment,
      lidar_x_offset_, lidar_y_offset_, lidar_yaw_offset_,
      near_roi_radius_, near_roi_x_min_, roi_x_min_, roi_x_max_, roi_y_half_width_);
    const auto cluster_indices = BreakpointClustering(
      roi_ranges, scan->angle_min, scan->angle_increment, range_threshold_,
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
          angle, roi_ranges[index], lidar_x_offset_, lidar_y_offset_, lidar_yaw_offset_));
      }
      clusters.push_back(std::move(points));
    }

    const auto candidates = FilterObstacleCandidates(
      clusters, obstacle_diameter_min_, obstacle_diameter_max_,
      static_cast<std::size_t>(min_cluster_points_),
      static_cast<std::size_t>(max_cluster_points_));
    const Point2D lidar_origin{lidar_x_offset_, lidar_y_offset_};
    auto obstacles = DetectObstacles(
      clusters, lidar_origin, physical_obstacle_radius_, safety_radius_,
      obstacle_diameter_min_, obstacle_diameter_max_,
      static_cast<std::size_t>(min_cluster_points_),
      static_cast<std::size_t>(max_cluster_points_));

    if (require_camera_confirmation_) {
      bool camera_is_fresh = false;
      std::vector<DetectedObstacle> camera_obstacles;
      if (latest_camera_obstacles_) {
        const rclcpp::Time lidar_stamp(scan->header.stamp);
        const rclcpp::Time camera_stamp(latest_camera_obstacles_->header.stamp);
        const double age_sec = std::abs((lidar_stamp - camera_stamp).seconds());
        camera_is_fresh = age_sec <= camera_max_age_sec_ &&
          latest_camera_obstacles_->header.frame_id == "base_link";
        if (camera_is_fresh) {
          camera_obstacles.reserve(latest_camera_obstacles_->obstacles.size());
          for (const auto & item : latest_camera_obstacles_->obstacles) {
            camera_obstacles.push_back(DetectedObstacle{item.x, item.y, item.radius});
          }
          obstacles = FilterByCameraConfirmation(
            obstacles, camera_obstacles, camera_match_distance_);
        }
      }
      if (!camera_is_fresh) {
        obstacles.clear();
        recent_obstacles_.clear();
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "camera confirmation unavailable or stale; publishing no obstacles");
      }
    }

    recent_obstacles_ = UpdateHold(recent_obstacles_, obstacles, hold_match_distance_,
        hold_frames_);
    const auto held_obstacles = HoldResultToTuples(recent_obstacles_);

    if (publish_debug_markers_) {
      PublishDebugMarkers(scan->header.stamp, clusters, candidates, held_obstacles);
    }
    amet_msgs::msg::ObstacleArray output;
    output.header.stamp = scan->header.stamp;
    output.header.frame_id = "base_link";
    output.obstacles.reserve(held_obstacles.size());
    for (const auto & item : held_obstacles) {
      amet_msgs::msg::Obstacle obstacle;
      obstacle.x = static_cast<float>(item.x);
      obstacle.y = static_cast<float>(item.y);
      obstacle.radius = static_cast<float>(item.radius);
      output.obstacles.push_back(obstacle);
    }
    publisher_->publish(output);
  }

  // 1초마다 최근 콜백들의 지연을 요약해 낸다. road_sem_node의 latency_log_period_sec
  // 과 같은 발상 — bag 하나로 인지·라이다·판제 지연을 나란히 비교하려는 것이다.
  void ReportLatencyIfDue()
  {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed_sec = std::chrono::duration<double>(
      now - latency_report_started_at_).count();
    if (elapsed_sec < 1.0 || callback_ms_samples_.empty()) {
      return;
    }
    std::vector<double> sorted_samples = callback_ms_samples_;
    std::sort(sorted_samples.begin(), sorted_samples.end());
    const double median_ms = sorted_samples[sorted_samples.size() / 2];
    const double max_ms = sorted_samples.back();
    const double hz = static_cast<double>(callback_ms_samples_.size()) / elapsed_sec;

    std::ostringstream json;
    json << "{\"hz\": " << std::round(hz * 100.0) / 100.0
         << ", \"callback_ms_median\": " << std::round(median_ms * 100.0) / 100.0
         << ", \"callback_ms_max\": " << std::round(max_ms * 100.0) / 100.0
         << ", \"samples\": " << callback_ms_samples_.size() << "}";
    std_msgs::msg::String message;
    message.data = json.str();
    latency_publisher_->publish(message);

    callback_ms_samples_.clear();
    latency_report_started_at_ = now;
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
    const auto lifetime_ns = static_cast<int64_t>(debug_marker_lifetime_sec_ * 1e9);
    marker.lifetime.sec = static_cast<int32_t>(lifetime_ns / 1000000000LL);
    marker.lifetime.nanosec = static_cast<uint32_t>(lifetime_ns % 1000000000LL);
    return marker;
  }

  void PublishDebugMarkers(
    const builtin_interfaces::msg::Time & stamp,
    const std::vector<std::vector<Point2D>> & clusters,
    const std::vector<std::vector<Point2D>> & candidates,
    const std::vector<DetectedObstacle> & obstacles)
  {
    visualization_msgs::msg::MarkerArray message;
    auto clear = BaseMarker(stamp, "clear", 0, visualization_msgs::msg::Marker::POINTS);
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    message.markers.push_back(clear);

    auto forward_boundary = BaseMarker(
      stamp, "00_forward_roi", 0, visualization_msgs::msg::Marker::LINE_STRIP);
    forward_boundary.scale.x = 0.015;
    forward_boundary.color.g = 1.0F;
    forward_boundary.color.b = 1.0F;
    forward_boundary.color.a = 0.9F;
    const std::array<std::pair<double, double>, 5> corners{{
      {roi_x_min_, -roi_y_half_width_},
      {roi_x_min_, roi_y_half_width_},
      {roi_x_max_, roi_y_half_width_},
      {roi_x_max_, -roi_y_half_width_},
      {roi_x_min_, -roi_y_half_width_}}};
    for (const auto & [x, y] : corners) {
      geometry_msgs::msg::Point point;
      point.x = x;
      point.y = y;
      point.z = 0.01;
      forward_boundary.points.push_back(point);
    }
    message.markers.push_back(std::move(forward_boundary));

    auto near_boundary = BaseMarker(
      stamp, "00_near_roi", 0, visualization_msgs::msg::Marker::LINE_STRIP);
    near_boundary.scale.x = 0.015;
    near_boundary.color.g = 1.0F;
    near_boundary.color.b = 1.0F;
    near_boundary.color.a = 0.9F;
    const double angle_limit = std::acos(std::clamp(
      near_roi_x_min_ / near_roi_radius_, -1.0, 1.0));
    constexpr int c_NEAR_ARC_SEGMENTS = 48;
    for (int index = 0; index <= c_NEAR_ARC_SEGMENTS; ++index) {
      const double ratio = static_cast<double>(index) / c_NEAR_ARC_SEGMENTS;
      const double angle = -angle_limit + 2.0 * angle_limit * ratio;
      geometry_msgs::msg::Point point;
      point.x = near_roi_radius_ * std::cos(angle);
      point.y = near_roi_radius_ * std::sin(angle);
      point.z = 0.01;
      near_boundary.points.push_back(point);
    }
    // Close the clipped disk along x=near_roi_x_min_ so RViz shows the exact ROI.
    near_boundary.points.push_back(near_boundary.points.front());
    message.markers.push_back(std::move(near_boundary));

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
      std::ostringstream text;
      text.precision(2);
      text << std::fixed << "points=" << candidate.size() << " w=" <<
        ClusterWidth(candidate) << "m";
      label.text = text.str();
      message.markers.push_back(std::move(label));
      ++marker_id;
    }

    marker_id = 0;
    for (const auto & obstacle : obstacles) {
      auto center = BaseMarker(
        stamp, "04_centers", marker_id, visualization_msgs::msg::Marker::SPHERE);
      center.pose.position.x = obstacle.x;
      center.pose.position.y = obstacle.y;
      center.pose.position.z = 0.06;
      center.scale.x = 0.08;
      center.scale.y = 0.08;
      center.scale.z = 0.08;
      center.color.r = 1.0F;
      center.color.g = 0.25F;
      center.color.a = 1.0F;
      message.markers.push_back(std::move(center));

      auto area = BaseMarker(
        stamp, "05_safety_areas", marker_id, visualization_msgs::msg::Marker::CYLINDER);
      area.pose.position.x = obstacle.x;
      area.pose.position.y = obstacle.y;
      area.pose.position.z = 0.01;
      area.scale.x = obstacle.radius * 2.0;
      area.scale.y = obstacle.radius * 2.0;
      area.scale.z = 0.02;
      area.color.r = 1.0F;
      area.color.g = 0.05F;
      area.color.a = 0.35F;
      message.markers.push_back(std::move(area));
      ++marker_id;
    }
    debug_publisher_->publish(message);
  }

  double range_threshold_{0.10};
  double min_valid_range_{0.10};
  double max_valid_range_{5.00};
  double near_roi_radius_{0.70};
  double near_roi_x_min_{-0.20};
  double roi_x_min_{0.0};
  double roi_x_max_{1.40};
  double roi_y_half_width_{0.90};
  double obstacle_diameter_min_{0.10};
  double obstacle_diameter_max_{0.40};
  int min_cluster_points_{3};
  int max_cluster_points_{100};
  double physical_obstacle_radius_{0.06};
  double safety_radius_{0.14};
  double lidar_x_offset_{0.0};
  double lidar_y_offset_{0.0};
  double lidar_yaw_offset_{0.0};
  double hold_match_distance_{0.30};
  int hold_frames_{1};
  bool require_camera_confirmation_{false};
  double camera_match_distance_{0.50};
  double camera_max_age_sec_{0.25};
  bool publish_debug_markers_{true};
  double debug_marker_lifetime_sec_{0.25};
  std::vector<HeldObstacle> recent_obstacles_;
  amet_msgs::msg::ObstacleArray::ConstSharedPtr latest_camera_obstacles_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  rclcpp::Subscription<amet_msgs::msg::ObstacleArray>::SharedPtr camera_subscription_;
  rclcpp::Publisher<amet_msgs::msg::ObstacleArray>::SharedPtr publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr latency_publisher_;
  std::vector<double> callback_ms_samples_;
  std::chrono::steady_clock::time_point latency_report_started_at_;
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
