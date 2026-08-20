#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>

#include "amet_msgs/msg/perception_state.hpp"
#include "yellow_centerline.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "std_msgs/msg/float64.hpp"

namespace amet_perception
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr char kDebugWindowName[] = "AMET perception";

YellowCenterlineConfig declare_yellow_centerline_parameters(rclcpp::Node & node)
{
  YellowCenterlineConfig config;
  config.image_width = node.declare_parameter<int>("image_width", 480);
  config.image_height = node.declare_parameter<int>("image_height", 360);
  config.roi_y_start = node.declare_parameter<int>("roi_y_start", 120);

  config.horizontal_fov_rad = node.declare_parameter<double>(
    "horizontal_fov_rad", 1.7453);
  config.camera_pitch_down_deg = node.declare_parameter<double>(
    "camera_pitch_down_deg", 17.0);
  config.camera_x_m = node.declare_parameter<double>("camera_x_m", 0.107583);
  config.camera_y_m = node.declare_parameter<double>("camera_y_m", 0.0);
  config.camera_z_m = node.declare_parameter<double>("camera_z_m", 0.138362);

  config.yellow_low = cv::Scalar(
    node.declare_parameter<int>("yellow_h_low", 0),
    node.declare_parameter<int>("yellow_s_low", 126),
    node.declare_parameter<int>("yellow_v_low", 98));
  config.yellow_high = cv::Scalar(
    node.declare_parameter<int>("yellow_h_high", 24),
    node.declare_parameter<int>("yellow_s_high", 255),
    node.declare_parameter<int>("yellow_v_high", 255));

  config.x_min_m = node.declare_parameter<double>("bev_x_min_m", 0.20);
  config.x_max_m = node.declare_parameter<double>("bev_x_max_m", 2.00);
  config.y_min_m = node.declare_parameter<double>("bev_y_min_m", -0.50);
  config.y_max_m = node.declare_parameter<double>("bev_y_max_m", 0.50);
  config.resolution_m_per_pixel = node.declare_parameter<double>(
    "bev_resolution_m_per_pixel", 0.005);

  config.min_component_area = node.declare_parameter<int>(
    "min_component_area", 4);
  config.max_component_area = node.declare_parameter<int>(
    "max_component_area", 20000);
  config.ransac_iterations = node.declare_parameter<int>(
    "ransac_iterations", 300);
  config.ransac_distance_threshold_m = node.declare_parameter<double>(
    "ransac_distance_threshold_m", 0.03);
  config.min_line_inliers = node.declare_parameter<int>("min_line_inliers", 2);
  config.corner_min_angle_deg = node.declare_parameter<double>(
    "corner_min_angle_deg", 65.0);
  config.path_step_m = node.declare_parameter<double>("path_step_m", 0.03);
  config.control_lookahead_m = node.declare_parameter<double>(
    "control_lookahead_m", 0.50);
  return config;
}

}  // namespace

class PerceptionNode : public rclcpp::Node
{
public:
  PerceptionNode()
  : Node("amet_perception")
  {
    const std::string camera_topic = declare_parameter<std::string>(
      "camera_topic", "/camera/image_raw/compressed");
    const std::string tilt_topic = declare_parameter<std::string>(
      "camera_tilt_topic", "/camera/tilt");
    const std::string output_topic = declare_parameter<std::string>(
      "output_topic", "/amet/perception/state");
    const std::string debug_topic = declare_parameter<std::string>(
      "debug_topic", "/amet/debug/perception/compressed");

    const double publish_rate_hz = declare_parameter<double>("publish_rate_hz", 10.0);
    sensor_timeout_sec_ = declare_parameter<double>("sensor_timeout_sec", 0.5);
    placeholder_valid_ = declare_parameter<bool>("placeholder_valid", false);

    camera_tilt_enabled_ = declare_parameter<bool>("camera_tilt_enabled", true);
    camera_tilt_command_deg_ = declare_parameter<double>(
      "camera_tilt_command_deg", -15.0);
    camera_settle_sec_ = declare_parameter<double>("camera_settle_sec", 0.5);

    debug_mode_ = parse_debug_mode(
      declare_parameter<std::string>("debug_mode", "light"));
    debug_window_enabled_ = declare_parameter<bool>("debug_window", false);
    const double debug_publish_rate_hz = declare_parameter<double>(
      "debug_publish_rate_hz", 5.0);
    debug_jpeg_quality_ = declare_parameter<int>("debug_jpeg_quality", 75);

    if (publish_rate_hz <= 0.0 || sensor_timeout_sec_ <= 0.0) {
      throw std::invalid_argument("publish rate and sensor timeout must be positive");
    }
    if (camera_settle_sec_ < 0.0) {
      throw std::invalid_argument("camera_settle_sec cannot be negative");
    }
    if (debug_publish_rate_hz <= 0.0) {
      throw std::invalid_argument("debug_publish_rate_hz must be positive");
    }
    if (debug_jpeg_quality_ < 1 || debug_jpeg_quality_ > 100) {
      throw std::invalid_argument("debug_jpeg_quality must be in [1, 100]");
    }

    yellow_centerline_ = std::make_unique<YellowCenterline>(
      declare_yellow_centerline_parameters(*this));
    debug_period_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / debug_publish_rate_hz));

    state_publisher_ = create_publisher<amet_msgs::msg::PerceptionState>(
      output_topic, rclcpp::QoS(10));
    if (debug_mode_ != DebugMode::kOff) {
      debug_publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(
        debug_topic, rclcpp::SensorDataQoS().keep_last(1));
    }

    image_subscription_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      camera_topic, rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&PerceptionNode::on_image, this, std::placeholders::_1));

    if (camera_tilt_enabled_) {
      tilt_publisher_ = create_publisher<std_msgs::msg::Float64>(
        tilt_topic, rclcpp::QoS(1).reliable());
      tilt_timer_ = create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&PerceptionNode::try_publish_camera_tilt, this));
    } else {
      camera_tilt_sent_ = true;
      camera_ready_at_ = std::chrono::steady_clock::now();
    }

    state_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(1.0 / publish_rate_hz)),
      std::bind(&PerceptionNode::publish_state, this));

    RCLCPP_INFO(
      get_logger(),
      "perception ready: camera=%s, tilt=%.2f deg, debug=%s, BEV=%dx%d",
      camera_topic.c_str(), camera_tilt_command_deg_, debug_mode_name(debug_mode_),
      yellow_centerline_->bev_width(), yellow_centerline_->bev_height());
  }

  ~PerceptionNode() override
  {
    if (debug_window_enabled_ && debug_window_created_) {
      cv::destroyWindow(kDebugWindowName);
    }
  }

private:
  void try_publish_camera_tilt()
  {
    if (camera_tilt_sent_) {
      return;
    }
    if (tilt_publisher_->get_subscription_count() == 0U) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "waiting for a subscriber on the camera tilt topic");
      return;
    }

    std_msgs::msg::Float64 command;
    command.data = camera_tilt_command_deg_ * kPi / 180.0;
    tilt_publisher_->publish(command);
    camera_tilt_sent_ = true;
    camera_ready_at_ = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(camera_settle_sec_));
    tilt_timer_->cancel();
    RCLCPP_INFO(
      get_logger(), "published camera tilt once: %.6f rad (%.2f deg)",
      command.data, camera_tilt_command_deg_);
  }

  void on_image(const sensor_msgs::msg::CompressedImage::ConstSharedPtr message)
  {
    const auto received_at = std::chrono::steady_clock::now();
    {
      std::lock_guard<std::mutex> lock(result_mutex_);
      last_camera_received_at_ = received_at;
      camera_received_ = true;
    }

    if (!camera_tilt_sent_ || received_at < camera_ready_at_) {
      return;
    }
    if (message->data.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "received an empty compressed image");
      return;
    }

    const cv::Mat encoded(
      1, static_cast<int>(message->data.size()), CV_8UC1,
      const_cast<unsigned char *>(message->data.data()));
    const cv::Mat frame = cv::imdecode(encoded, cv::IMREAD_COLOR);
    if (frame.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "failed to decode the camera JPEG frame");
      return;
    }

    PerceptionResult result;
    try {
      result = yellow_centerline_->process(frame, debug_mode_ == DebugMode::kFull);
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "perception frame rejected: %s", error.what());
      return;
    }

    {
      std::lock_guard<std::mutex> lock(result_mutex_);
      latest_result_ = result;
      last_result_received_at_ = received_at;
      result_received_ = true;
    }

    render_and_publish_debug(frame, result, *message, received_at);
  }

  void render_and_publish_debug(
    const cv::Mat & frame, const PerceptionResult & result,
    const sensor_msgs::msg::CompressedImage & source,
    std::chrono::steady_clock::time_point received_at)
  {
    if (debug_mode_ == DebugMode::kOff || received_at < next_debug_at_) {
      return;
    }
    next_debug_at_ = received_at + debug_period_;

    cv::Mat visualization;
    if (debug_mode_ == DebugMode::kFull) {
      visualization = yellow_centerline_->render_full(frame, result);
    } else {
      visualization = yellow_centerline_->render_light(frame, result);
    }

    if (debug_publisher_) {
      sensor_msgs::msg::CompressedImage debug_message;
      debug_message.header = source.header;
      debug_message.format = "jpeg";
      if (cv::imencode(
          ".jpg", visualization, debug_message.data,
          {cv::IMWRITE_JPEG_QUALITY, debug_jpeg_quality_}))
      {
        debug_publisher_->publish(debug_message);
      }
    }

    if (debug_window_enabled_) {
      if (!debug_window_created_) {
        cv::namedWindow(kDebugWindowName, cv::WINDOW_NORMAL);
        debug_window_created_ = true;
      }
      cv::imshow(kDebugWindowName, visualization);
      cv::waitKey(1);
    }
  }

  void publish_state()
  {
    const auto now_steady = std::chrono::steady_clock::now();
    bool camera_fresh = false;
    bool result_fresh = false;
    bool have_result = false;
    PerceptionResult result;

    {
      std::lock_guard<std::mutex> lock(result_mutex_);
      if (camera_received_) {
        camera_fresh = std::chrono::duration<double>(
          now_steady - last_camera_received_at_).count() <= sensor_timeout_sec_;
      }
      if (result_received_) {
        result_fresh = std::chrono::duration<double>(
          now_steady - last_result_received_at_).count() <= sensor_timeout_sec_;
        result = latest_result_;
        have_result = true;
      }
    }

    amet_msgs::msg::PerceptionState state;
    state.stamp = now().to_msg();
    if (placeholder_valid_ && camera_fresh) {
      state.valid = true;
    } else if (have_result && result_fresh && result.valid) {
      state.valid = true;
      state.road_lateral_error_m = static_cast<float>(result.lateral_error_m);
      state.road_heading_error_rad = static_cast<float>(result.heading_error_rad);
    } else {
      state.valid = false;
    }
    state.traffic_state = amet_msgs::msg::PerceptionState::TRAFFIC_UNKNOWN;
    state_publisher_->publish(state);
  }

  std::unique_ptr<YellowCenterline> yellow_centerline_;
  DebugMode debug_mode_{DebugMode::kOff};
  bool debug_window_enabled_{false};
  bool debug_window_created_{false};
  int debug_jpeg_quality_{75};
  std::chrono::steady_clock::duration debug_period_{};
  std::chrono::steady_clock::time_point next_debug_at_{};

  bool camera_tilt_enabled_{true};
  bool camera_tilt_sent_{false};
  double camera_tilt_command_deg_{-15.0};
  double camera_settle_sec_{0.5};
  std::chrono::steady_clock::time_point camera_ready_at_{};

  double sensor_timeout_sec_{0.5};
  bool placeholder_valid_{false};
  std::mutex result_mutex_;
  PerceptionResult latest_result_;
  bool camera_received_{false};
  bool result_received_{false};
  std::chrono::steady_clock::time_point last_camera_received_at_{};
  std::chrono::steady_clock::time_point last_result_received_at_{};

  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr image_subscription_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr tilt_publisher_;
  rclcpp::Publisher<amet_msgs::msg::PerceptionState>::SharedPtr state_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr debug_publisher_;
  rclcpp::TimerBase::SharedPtr tilt_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

}  // namespace amet_perception

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<amet_perception::PerceptionNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("amet_perception"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
