#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "amet_traffic_light/traffic_light.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "std_msgs/msg/bool.hpp"

namespace amet_traffic_light
{
namespace
{

TrafficLightConfig declare_config(rclcpp::Node & node)
{
  TrafficLightConfig config;
  config.roi_x_start = node.declare_parameter<int>("roi_x_start", 300);

  config.red1_low = cv::Scalar(
    node.declare_parameter<int>("red1_h_low", 0),
    node.declare_parameter<int>("red1_s_low", 170),
    node.declare_parameter<int>("red1_v_low", 156));
  config.red1_high = cv::Scalar(
    node.declare_parameter<int>("red1_h_high", 8),
    node.declare_parameter<int>("red1_s_high", 255),
    node.declare_parameter<int>("red1_v_high", 255));
  config.red2_low = cv::Scalar(
    node.declare_parameter<int>("red2_h_low", 170),
    node.declare_parameter<int>("red2_s_low", 170),
    node.declare_parameter<int>("red2_v_low", 156));
  config.red2_high = cv::Scalar(
    node.declare_parameter<int>("red2_h_high", 179),
    node.declare_parameter<int>("red2_s_high", 255),
    node.declare_parameter<int>("red2_v_high", 255));
  config.green_low = cv::Scalar(
    node.declare_parameter<int>("green_h_low", 34),
    node.declare_parameter<int>("green_s_low", 113),
    node.declare_parameter<int>("green_v_low", 191));
  config.green_high = cv::Scalar(
    node.declare_parameter<int>("green_h_high", 85),
    node.declare_parameter<int>("green_s_high", 255),
    node.declare_parameter<int>("green_v_high", 255));

  config.red_pixel_threshold = node.declare_parameter<int>("red_pixel_threshold", 50);
  config.green_pixel_threshold = node.declare_parameter<int>("green_pixel_threshold", 50);
  return config;
}

}  // namespace

class TrafficLightNode final : public rclcpp::Node
{
public:
  TrafficLightNode()
  : Node("traffic_light_detector"), detector_(declare_config(*this))
  {
    camera_topic_ = declare_parameter<std::string>(
      "camera_topic", "/camera/image_raw/compressed");
    const std::string output_topic = declare_parameter<std::string>(
      "green_flag_topic", "/traffic_light/green_flag");
    green_confirm_frames_ = declare_parameter<int>("green_confirm_frames", 1);
    flag_publish_duration_sec_ = declare_parameter<double>(
      "green_flag_publish_duration_sec", 5.0);
    flag_publish_rate_hz_ = declare_parameter<double>("green_flag_publish_rate_hz", 15.0);
    visualization_enabled_ = declare_parameter<bool>("visualization", false);
    if (green_confirm_frames_ < 1 || flag_publish_duration_sec_ <= 0.0 ||
      flag_publish_rate_hz_ <= 0.0)
    {
      throw std::invalid_argument("confirmation and publish timing parameters are invalid");
    }

    green_publisher_ = create_publisher<std_msgs::msg::Bool>(
      output_topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    create_camera_subscription();

    RCLCPP_INFO(
      get_logger(),
      "traffic light ready: camera=%s output=%s roi_x=%d visualization=%s",
      camera_topic_.c_str(), output_topic.c_str(), detector_.config().roi_x_start,
      visualization_enabled_ ? "ON" : "OFF");
  }

  ~TrafficLightNode() override
  {
    if (visualization_enabled_) {
      cv::destroyAllWindows();
    }
  }

private:
  void create_camera_subscription()
  {
    camera_subscription_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      camera_topic_, rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&TrafficLightNode::on_image, this, std::placeholders::_1));
  }

  void publish_flag(bool value)
  {
    std_msgs::msg::Bool message;
    message.data = value;
    green_publisher_->publish(message);
  }

  void start_green_broadcast()
  {
    if (green_timer_) {
      return;
    }
    green_latched_ = true;
    publish_flag(true);

    // 첫 GREEN 이후 구독을 제거해 JPEG·HSV·마스크 연산을 완전히 중단한다.
    camera_subscription_.reset();
    green_deadline_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(flag_publish_duration_sec_));
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / flag_publish_rate_hz_));
    green_timer_ = create_wall_timer(period, std::bind(&TrafficLightNode::on_green_timer, this));
  }

  void on_green_timer()
  {
    if (std::chrono::steady_clock::now() < green_deadline_) {
      publish_flag(true);
      return;
    }
    green_timer_->cancel();
    green_timer_.reset();
    RCLCPP_INFO(get_logger(), "GREEN flag published for 5 seconds; shutting down");
    rclcpp::shutdown();
  }

  void show(const cv::Mat & frame, TrafficLightState state)
  {
    cv::Mat debug = frame.clone();
    const int roi_x = detector_.config().roi_x_start;
    cv::line(debug, {roi_x, 0}, {roi_x, debug.rows - 1}, {255, 255, 255}, 2);
    cv::Scalar color{255, 255, 255};
    if (state == TrafficLightState::kRed) {
      color = {0, 0, 255};
    } else if (state == TrafficLightState::kGreen) {
      color = {0, 255, 0};
    }
    cv::putText(
      debug, state_name(state), {10, 30}, cv::FONT_HERSHEY_SIMPLEX,
      0.8, color, 2, cv::LINE_AA);
    cv::imshow("Traffic Light Detector", debug);
    const int key = cv::waitKey(1) & 0xff;
    if (key == 'q' || key == 27) {
      rclcpp::shutdown();
    }
  }

  void on_image(const sensor_msgs::msg::CompressedImage::ConstSharedPtr message)
  {
    if (green_latched_) {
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

    TrafficLightResult result;
    try {
      result = detector_.process(frame);
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "traffic-light processing failed: %s", error.what());
      return;
    }

    if (result.state == TrafficLightState::kGreen) {
      if (green_count_ == 0) {
        first_green_time_ = std::chrono::steady_clock::now();
      }
      ++green_count_;
    } else {
      green_count_ = 0;
    }

    if (green_count_ >= green_confirm_frames_) {
      const double delay_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - first_green_time_).count();
      RCLCPP_INFO(
        get_logger(), "RED=%d GREEN=%d FLAG=true delay=%.1fms",
        result.red_pixels, result.green_pixels, delay_ms);
      start_green_broadcast();
      return;
    }

    publish_flag(false);
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000, "RED=%d GREEN=%d FLAG=false state=%s",
      result.red_pixels, result.green_pixels, state_name(result.state));
    if (visualization_enabled_) {
      show(frame, result.state);
    }
  }

  TrafficLight detector_;
  std::string camera_topic_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr green_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr camera_subscription_;
  rclcpp::TimerBase::SharedPtr green_timer_;
  int green_confirm_frames_{1};
  int green_count_{0};
  bool green_latched_{false};
  bool visualization_enabled_{false};
  double flag_publish_duration_sec_{5.0};
  double flag_publish_rate_hz_{15.0};
  std::chrono::steady_clock::time_point first_green_time_{};
  std::chrono::steady_clock::time_point green_deadline_{};
};

}  // namespace amet_traffic_light

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amet_traffic_light::TrafficLightNode>());
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
