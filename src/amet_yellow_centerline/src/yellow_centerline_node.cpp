#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "amet_msgs/msg/lane_point.hpp"
#include "amet_msgs/msg/planning_lane_result.hpp"
#include "amet_yellow_centerline/yellow_centerline.hpp"
#include "amet_yellow_centerline/yellow_centerline_visualizer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "std_msgs/msg/float64.hpp"

namespace amet_yellow_centerline
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

YellowCenterlineConfig declare_config(rclcpp::Node & node)
{
  YellowCenterlineConfig config;
  config.image_width = node.declare_parameter<int>("image_width", 480);
  config.image_height = node.declare_parameter<int>("image_height", 360);
  config.roi_y_start = node.declare_parameter<int>("roi_y_start", 120);
  config.horizontal_fov_rad = node.declare_parameter<double>(
    "horizontal_fov_rad", 1.7453);
  config.camera_pitch_down_deg = node.declare_parameter<double>(
    "camera_pitch_down_deg", 21.0);
  config.camera_x_m = node.declare_parameter<double>("camera_x_m", 0.107583);
  config.camera_y_m = node.declare_parameter<double>("camera_y_m", 0.0);
  config.camera_z_m = node.declare_parameter<double>("camera_z_m", 0.138362);

  config.yellow_low = cv::Scalar(
    node.declare_parameter<int>("yellow_h_low", 0),
    node.declare_parameter<int>("yellow_s_low", 69),
    node.declare_parameter<int>("yellow_v_low", 158));
  config.yellow_high = cv::Scalar(
    node.declare_parameter<int>("yellow_h_high", 18),
    node.declare_parameter<int>("yellow_s_high", 255),
    node.declare_parameter<int>("yellow_v_high", 255));
  config.distant_yellow_low = cv::Scalar(
    node.declare_parameter<int>("distant_yellow_h_low", 0),
    node.declare_parameter<int>("distant_yellow_s_low", 55),
    node.declare_parameter<int>("distant_yellow_v_low", 100));
  config.distant_yellow_high = cv::Scalar(
    node.declare_parameter<int>("distant_yellow_h_high", 18),
    node.declare_parameter<int>("distant_yellow_s_high", 255),
    node.declare_parameter<int>("distant_yellow_v_high", 255));

  config.x_min_m = node.declare_parameter<double>("bev_x_min_m", 0.15);
  config.x_max_m = node.declare_parameter<double>("bev_x_max_m", 2.0);
  config.y_min_m = node.declare_parameter<double>("bev_y_min_m", -0.5);
  config.y_max_m = node.declare_parameter<double>("bev_y_max_m", 0.5);
  config.primary_start_reject_max_image_y_px = node.declare_parameter<double>(
    "primary_start_reject_max_image_y_px", 180.0);
  return config;
}

}  // namespace

class YellowCenterlineNode : public rclcpp::Node
{
public:
  YellowCenterlineNode()
  : Node("amet_yellow_centerline")
  {
    const YellowCenterlineConfig config = declare_config(*this);
    detector_ = std::make_unique<YellowCenterline>(config);
    const std::string camera_topic = declare_parameter<std::string>(
      "camera_topic", "/camera/image_raw/compressed");
    const std::string tilt_topic = declare_parameter<std::string>(
      "camera_tilt_topic", "/camera/tilt");
    const std::string output_topic = declare_parameter<std::string>(
      "planning_lane_topic", "/amet/perception/planning_lane");
    visualization_enabled_ = declare_parameter<bool>("visualization", false);
    if (visualization_enabled_) {
      visualizer_ = std::make_unique<YellowCenterlineVisualizer>(config);
    }
    camera_tilt_enabled_ = declare_parameter<bool>("camera_tilt_enabled", true);
    tilt_command_deg_ = declare_parameter<double>("camera_tilt_command_deg", -15.0);
    tilt_period_sec_ = declare_parameter<double>("camera_tilt_period_sec", 5.0);
    camera_settle_sec_ = declare_parameter<double>("camera_settle_sec", 0.5);
    if (tilt_period_sec_ <= 0.0 || camera_settle_sec_ < 0.0) {
      throw std::invalid_argument("camera timing parameters are invalid");
    }

    result_publisher_ = create_publisher<amet_msgs::msg::PlanningLaneResult>(
      output_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    image_subscription_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      camera_topic,
      rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&YellowCenterlineNode::on_image, this, std::placeholders::_1));
    if (camera_tilt_enabled_) {
      tilt_publisher_ = create_publisher<std_msgs::msg::Float64>(
        tilt_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
      initial_tilt_timer_ = create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&YellowCenterlineNode::publish_initial_tilt, this));
      periodic_tilt_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::duration<double>(tilt_period_sec_)),
        std::bind(&YellowCenterlineNode::publish_tilt, this));
    } else {
      // 녹화 영상은 이미 정해진 피치에서 촬영됐으므로 명령·대기 없이
      // 들어오는 첫 bag 프레임부터 처리한다.
      tilt_sent_ = true;
      camera_ready_at_ = std::chrono::steady_clock::now();
    }

    RCLCPP_INFO(
      get_logger(),
      "yellow centerline ready: camera=%s, output=%s, tilt=%s, visualization=%s",
      camera_topic.c_str(), output_topic.c_str(),
      camera_tilt_enabled_ ? "ON" : "OFF (bag mode)",
      visualization_enabled_ ? "ON" : "OFF");
  }

private:
  void publish_initial_tilt()
  {
    if (tilt_sent_) {
      initial_tilt_timer_->cancel();
      return;
    }
    publish_tilt();
    if (tilt_sent_) {
      initial_tilt_timer_->cancel();
    }
  }

  void publish_tilt()
  {
    if (tilt_publisher_->get_subscription_count() == 0U) {
      return;
    }
    std_msgs::msg::Float64 command;
    command.data = tilt_command_deg_ * kPi / 180.0;
    tilt_publisher_->publish(command);
    if (tilt_sent_) {
      return;
    }
    tilt_sent_ = true;
    camera_ready_at_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(camera_settle_sec_));
    RCLCPP_INFO(
      get_logger(), "camera tilt: %.1f deg every %.1f sec",
      tilt_command_deg_, tilt_period_sec_);
  }

  void on_image(const sensor_msgs::msg::CompressedImage::ConstSharedPtr message)
  {
    if (!tilt_sent_ || std::chrono::steady_clock::now() < camera_ready_at_) {
      return;
    }
    const cv::Mat encoded(
      1, static_cast<int>(message->data.size()), CV_8UC1,
      const_cast<unsigned char *>(message->data.data()));
    const cv::Mat frame = cv::imdecode(encoded, cv::IMREAD_COLOR);
    if (frame.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "failed to decode compressed camera frame");
      return;
    }

    YellowCenterlineResult result;
    try {
      result = detector_->process(frame, ++frame_sequence_);
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "yellow centerline processing failed: %s", error.what());
      return;
    }

    amet_msgs::msg::PlanningLaneResult output;
    output.valid = result.valid;
    output.frame_sequence = result.frame_sequence;
    output.confidence = static_cast<float>(result.confidence);
    output.heading_rad = static_cast<float>(result.heading_rad);
    output.has_corner = result.has_corner;
    output.distance_to_corner_m = static_cast<float>(result.distance_to_corner_m);
    output.path.reserve(result.path.size());
    for (const MetricPoint & point : result.path) {
      amet_msgs::msg::LanePoint ros_point;
      ros_point.x = static_cast<float>(point.x);
      ros_point.y = static_cast<float>(point.y);
      output.path.push_back(ros_point);
    }

    // 이 C++ 패키지는 노란 중앙선 전용이다. 같은 메시지의 주행 가능
    // 영역과 흰선 필드는 기본 무효값/빈 배열로 명시적으로 남긴다.
    output.drivable_resolution_m = 0.0F;
    output.drivable_x_min_m = 0.0F;
    output.drivable_y_min_m = 0.0F;
    output.drivable_width = 0U;
    output.drivable_height = 0U;
    output.drivable_data.clear();

    output.white_left_valid = false;
    output.white_right_valid = false;
    output.white_center_valid = false;
    output.white_line1_valid = false;
    output.white_line2_valid = false;
    result_publisher_->publish(output);

    if (visualizer_ && !visualizer_->show(frame, result)) {
      RCLCPP_INFO(get_logger(), "q/Esc detected: shutting down");
      rclcpp::shutdown();
      return;
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "seq=%lu valid=%s centroids=%zu/%zu path=%zu corner=%s",
      static_cast<unsigned long>(result.frame_sequence),
      result.valid ? "true" : "false",
      result.accepted_centroid_count,
      result.raw_centroid_count,
      result.path.size(),
      result.has_corner ? "true" : "false");
  }

  std::unique_ptr<YellowCenterline> detector_;
  std::unique_ptr<YellowCenterlineVisualizer> visualizer_;
  rclcpp::Publisher<amet_msgs::msg::PlanningLaneResult>::SharedPtr result_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr tilt_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr image_subscription_;
  rclcpp::TimerBase::SharedPtr initial_tilt_timer_;
  rclcpp::TimerBase::SharedPtr periodic_tilt_timer_;
  bool tilt_sent_{false};
  bool camera_tilt_enabled_{true};
  bool visualization_enabled_{false};
  double tilt_command_deg_{-15.0};
  double tilt_period_sec_{5.0};
  double camera_settle_sec_{0.5};
  std::chrono::steady_clock::time_point camera_ready_at_{};
  std::uint64_t frame_sequence_{0};
};

}  // namespace amet_yellow_centerline

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amet_yellow_centerline::YellowCenterlineNode>());
  rclcpp::shutdown();
  return 0;
}
