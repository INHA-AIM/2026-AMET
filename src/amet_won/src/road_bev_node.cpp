#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "amet_won/road_bev.hpp"
#include "amet_won/road_bev_visualizer.hpp"
#include "amet_won/road_semantic_ncnn.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "std_msgs/msg/header.hpp"

namespace amet_won
{
namespace
{

RoadBevConfig declare_bev_config(rclcpp::Node & node)
{
  RoadBevConfig config;
  config.image_width = node.declare_parameter<int>("image_width", 480);
  config.image_height = node.declare_parameter<int>("image_height", 360);
  config.scan_y_start = node.declare_parameter<int>("scan_y_start", 121);
  config.scan_row_step_px = node.declare_parameter<int>("scan_row_step_px", 4);
  config.image_edge_margin_px = node.declare_parameter<int>("image_edge_margin_px", 2);
  config.min_component_area_px = node.declare_parameter<int>("min_component_area_px", 200);
  config.horizontal_fov_rad = node.declare_parameter<double>("horizontal_fov_rad", 1.7453);
  config.camera_pitch_down_deg = node.declare_parameter<double>(
    "camera_pitch_down_deg", 21.0);
  config.camera_x_m = node.declare_parameter<double>("camera_x_m", 0.107583);
  config.camera_y_m = node.declare_parameter<double>("camera_y_m", 0.0);
  config.camera_z_m = node.declare_parameter<double>("camera_z_m", 0.138362);
  config.bev_x_min_m = node.declare_parameter<double>("bev_x_min_m", 0.15);
  config.bev_x_max_m = node.declare_parameter<double>("bev_x_max_m", 2.0);
  config.bev_y_min_m = node.declare_parameter<double>("bev_y_min_m", -0.5);
  config.bev_y_max_m = node.declare_parameter<double>("bev_y_max_m", 0.5);
  config.bev_resolution_m = node.declare_parameter<double>("bev_resolution_m", 0.005);
  config.minimum_road_width_m = node.declare_parameter<double>(
    "minimum_road_width_m", 0.20);
  config.maximum_road_width_m = node.declare_parameter<double>(
    "maximum_road_width_m", 1.20);
  return config;
}

RoadSemanticConfig declare_semantic_config(
  rclcpp::Node & node,
  const RoadBevConfig & bev_config)
{
  RoadSemanticConfig config;
  config.image_width = bev_config.image_width;
  config.image_height = bev_config.image_height;
  config.output_y_start_px = node.declare_parameter<int>("output_y_start_px", 121);
  config.input_width = node.declare_parameter<int>("input_width", 320);
  config.input_height = node.declare_parameter<int>("input_height", 192);
  config.ncnn_threads = node.declare_parameter<int>("ncnn_threads", 1);
  config.logit_threshold = static_cast<float>(
    node.declare_parameter<double>("logit_threshold", 0.0));
  return config;
}

nav_msgs::msg::Path make_path(
  const std_msgs::msg::Header & source_header,
  const std::vector<MetricPoint> & points)
{
  nav_msgs::msg::Path path;
  path.header = source_header;
  path.header.frame_id = "base_link";
  path.poses.reserve(points.size());
  for (const MetricPoint & point : points) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = point.x;
    pose.pose.position.y = point.y;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  return path;
}

}  // namespace

class RoadBevNode : public rclcpp::Node
{
public:
  RoadBevNode()
  : Node("amet_won_road_bev")
  {
    const RoadBevConfig bev_config = declare_bev_config(*this);
    const RoadSemanticConfig semantic_config = declare_semantic_config(*this, bev_config);
    const std::string model_path = declare_parameter<std::string>("model_path", "");
    if (model_path.empty()) {
      throw std::invalid_argument("model_path must point to an NCNN model directory");
    }
    semantic_ = std::make_unique<RoadSemanticNcnn>(model_path, semantic_config);
    processor_ = std::make_unique<RoadBevProcessor>(bev_config);
    visualization_enabled_ = declare_parameter<bool>("visualization", true);
    if (visualization_enabled_) {
      visualizer_ = std::make_unique<RoadBevVisualizer>(*processor_);
    }

    const std::string camera_topic = declare_parameter<std::string>(
      "camera_topic", "/camera/image_raw/compressed");
    const std::string grid_topic = declare_parameter<std::string>(
      "drivable_grid_topic", "/amet/perception/drivable_bev");
    const std::string left_topic = declare_parameter<std::string>(
      "left_boundary_topic", "/amet/perception/road_left_boundary");
    const std::string right_topic = declare_parameter<std::string>(
      "right_boundary_topic", "/amet/perception/road_right_boundary");

    grid_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      grid_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    left_publisher_ = create_publisher<nav_msgs::msg::Path>(
      left_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    right_publisher_ = create_publisher<nav_msgs::msg::Path>(
      right_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    camera_subscription_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      camera_topic, rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&RoadBevNode::on_camera, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "C++ NCNN road BEV ready: camera=%s model=%s threads=%d visualization=%s BEV=%dx%d",
      camera_topic.c_str(), model_path.c_str(), semantic_config.ncnn_threads,
      visualization_enabled_ ? "ON" : "OFF",
      processor_->bev_width(), processor_->bev_height());
  }

private:
  void on_camera(const sensor_msgs::msg::CompressedImage::ConstSharedPtr message)
  {
    const auto frame_started = std::chrono::steady_clock::now();
    const cv::Mat encoded(
      1, static_cast<int>(message->data.size()), CV_8UC1,
      const_cast<unsigned char *>(message->data.data()));
    const cv::Mat frame = cv::imdecode(encoded, cv::IMREAD_COLOR);
    if (frame.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "failed to decode compressed camera frame");
      return;
    }

    RoadSemanticResult semantic_result;
    RoadBevResult bev_result;
    try {
      semantic_result = semantic_->infer(frame);
      bev_result = processor_->process(semantic_result.road_mask);
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "C++ road inference/BEV failed: %s", error.what());
      return;
    }
    publish_result(message->header, bev_result);
    if (visualizer_ && !visualizer_->show(frame, bev_result)) {
      RCLCPP_INFO(get_logger(), "q/Esc detected: shutting down");
      rclcpp::shutdown();
      return;
    }

    const double total_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - frame_started).count();
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "road=%s rows=%zu inference=%.2fms total=%.2fms BEV_pixels=%d",
      bev_result.valid ? "valid" : "invalid", bev_result.rows.size(),
      semantic_result.inference_ms, total_ms, cv::countNonZero(bev_result.drivable_bev));
  }

  void publish_result(
    const std_msgs::msg::Header & source_header,
    const RoadBevResult & result)
  {
    const RoadBevConfig & config = processor_->config();
    nav_msgs::msg::OccupancyGrid grid;
    grid.header = source_header;
    grid.header.frame_id = "base_link";
    grid.info.resolution = static_cast<float>(config.bev_resolution_m);
    grid.info.width = static_cast<std::uint32_t>(processor_->bev_height());
    grid.info.height = static_cast<std::uint32_t>(processor_->bev_width());
    grid.info.origin.position.x = config.bev_x_min_m;
    grid.info.origin.position.y = config.bev_y_min_m;
    grid.info.origin.orientation.w = 1.0;
    grid.data.resize(static_cast<std::size_t>(grid.info.width) * grid.info.height, 100);
    for (std::uint32_t y_index = 0; y_index < grid.info.height; ++y_index) {
      const int source_column = processor_->bev_width() - 1 - static_cast<int>(y_index);
      for (std::uint32_t x_index = 0; x_index < grid.info.width; ++x_index) {
        const int source_row = processor_->bev_height() - 1 - static_cast<int>(x_index);
        const std::size_t output_index =
          static_cast<std::size_t>(y_index) * grid.info.width + x_index;
        grid.data[output_index] =
          result.drivable_bev.at<unsigned char>(source_row, source_column) != 0U ? 0 : 100;
      }
    }
    grid_publisher_->publish(grid);
    left_publisher_->publish(make_path(source_header, result.left_boundary));
    right_publisher_->publish(make_path(source_header, result.right_boundary));
  }

  std::unique_ptr<RoadSemanticNcnn> semantic_;
  std::unique_ptr<RoadBevProcessor> processor_;
  std::unique_ptr<RoadBevVisualizer> visualizer_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr left_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr right_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr camera_subscription_;
  bool visualization_enabled_{true};
};

}  // namespace amet_won

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<amet_won::RoadBevNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("amet_won_road_bev"), "%s", error.what());
  }
  rclcpp::shutdown();
  return 0;
}
