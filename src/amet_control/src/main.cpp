#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "Control/control.hpp"
#include "amet_msgs/msg/planning_lane_result.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace amet_control
{

class ControlNode final : public rclcpp::Node
{
public:
  ControlNode()
  : Node("amet_control"), steady_clock_(RCL_STEADY_TIME)
  {
    const auto input_topic = declare_parameter<std::string>(
      "input_topic", "/amet/perception/planning_lane");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odom");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/cmd_vel");
    const float64 publish_rate_hz = declare_parameter<float64>("publish_rate_hz", 20.0);
    input_timeout_sec_ = declare_parameter<float64>("input_timeout_sec", 0.5);
    odom_timeout_sec_ = declare_parameter<float64>("odom_timeout_sec", 0.5);
    enable_motion_ = declare_parameter<bool>("enable_motion", false);

    parameters_.wheelbase_m = declare_parameter<float64>("wheelbase_m", 0.18);
    parameters_.control_point_offset_m = declare_parameter<float64>(
      "control_point_offset_m", 0.0);
    parameters_.cruise_speed_mps = declare_parameter<float64>("cruise_speed_mps", 0.10);
    parameters_.corner_speed_mps = declare_parameter<float64>("corner_speed_mps", 0.06);
    parameters_.corner_slow_distance_m = declare_parameter<float64>(
      "corner_slow_distance_m", 0.65);
    parameters_.lookahead_min_m = declare_parameter<float64>("lookahead_min_m", 0.12);
    parameters_.lookahead_max_m = declare_parameter<float64>("lookahead_max_m", 0.40);
    parameters_.lookahead_speed_gain_sec = declare_parameter<float64>(
      "lookahead_speed_gain_sec", 1.0);
    parameters_.corner_lookahead_m = declare_parameter<float64>(
      "corner_lookahead_m", 0.06);
    parameters_.enable_corner_shortcut = declare_parameter<bool>(
      "enable_corner_shortcut", true);
    parameters_.corner_shortcut_lookahead_m = declare_parameter<float64>(
      "corner_shortcut_lookahead_m", 0.25);
    parameters_.corner_shortcut_stanley_gain_scale = declare_parameter<float64>(
      "corner_shortcut_stanley_gain_scale", 0.40);
    parameters_.minimum_confidence = declare_parameter<float64>("minimum_confidence", 0.50);
    parameters_.stanley_gain_low_speed = declare_parameter<float64>(
      "stanley_gain_low_speed", 1.4);
    parameters_.stanley_gain_high_speed = declare_parameter<float64>(
      "stanley_gain_high_speed", 0.1);
    parameters_.gain_speed_min_mps = declare_parameter<float64>(
      "gain_speed_min_mps", 0.0);
    parameters_.gain_speed_max_mps = declare_parameter<float64>(
      "gain_speed_max_mps", 1.0);
    parameters_.stanley_softening_mps = declare_parameter<float64>(
      "stanley_softening_mps", 0.3);
    parameters_.maximum_speed_mps = declare_parameter<float64>("maximum_speed_mps", 0.30);
    parameters_.maximum_steering_angle_rad = declare_parameter<float64>(
      "maximum_steering_angle_rad", 0.60);
    parameters_.maximum_steering_rate_rps = declare_parameter<float64>(
      "maximum_steering_rate_rps", 1.5);
    parameters_.maximum_yaw_rate_rps = declare_parameter<float64>(
      "maximum_yaw_rate_rps", 0.80);
    parameters_.maximum_lateral_acceleration_mps2 = declare_parameter<float64>(
      "maximum_lateral_acceleration_mps2", 0.40);
    parameters_.maximum_acceleration_mps2 = declare_parameter<float64>(
      "maximum_acceleration_mps2", 0.25);
    parameters_.maximum_deceleration_mps2 = declare_parameter<float64>(
      "maximum_deceleration_mps2", 0.50);

    if (!IsFinite(publish_rate_hz) || publish_rate_hz <= 0.0 ||
      !IsFinite(input_timeout_sec_) || input_timeout_sec_ <= 0.0 ||
      !IsFinite(odom_timeout_sec_) || odom_timeout_sec_ <= 0.0)
    {
      throw std::invalid_argument("rates and timeouts must be finite and positive");
    }
    ValidateControlParameters(parameters_);

    publisher_ = create_publisher<geometry_msgs::msg::Twist>(
      output_topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    lane_subscription_ = create_subscription<amet_msgs::msg::PlanningLaneResult>(
      input_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
      std::bind(&ControlNode::OnLane, this, std::placeholders::_1));
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic,
      rclcpp::SensorDataQoS(),
      std::bind(&ControlNode::OnOdometry, this, std::placeholders::_1));

    const auto period = std::chrono::duration<float64>(1.0 / publish_rate_hz);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&ControlNode::PublishCommand, this));
    last_control_time_ = steady_clock_.now();

    RCLCPP_WARN(
      get_logger(),
      "Advanced Stanley control %s; lane=%s, odom=%s, output=%s, wheelbase=%.3fm",
      enable_motion_ ? "ENABLED" : "DISABLED", input_topic.c_str(), odom_topic.c_str(),
      output_topic.c_str(), parameters_.wheelbase_m);
  }

private:
  void OnLane(const amet_msgs::msg::PlanningLaneResult::SharedPtr message)
  {
    const auto received_at = steady_clock_.now();
    std::lock_guard<std::mutex> lock(state_mutex_);
    const bool previous_is_stale = has_lane_ &&
      (received_at - last_lane_time_).seconds() > input_timeout_sec_;
    if (has_lane_ && !previous_is_stale && message->frame_sequence <= last_frame_sequence_) {
      return;
    }

    latest_lane_.valid = message->valid;
    latest_lane_.frame_sequence = message->frame_sequence;
    latest_lane_.confidence = message->confidence;
    latest_lane_.heading_rad = message->heading_rad;
    latest_lane_.has_corner = message->has_corner;
    latest_lane_.distance_to_corner_m = message->distance_to_corner_m;
    latest_lane_.path.clear();
    latest_lane_.path.reserve(message->path.size());
    for (const auto & point : message->path) {
      latest_lane_.path.push_back(Point2D{point.x, point.y});
    }

    last_frame_sequence_ = message->frame_sequence;
    last_lane_time_ = received_at;
    has_lane_ = true;
  }

  void OnOdometry(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    actual_speed_mps_ = message->twist.twist.linear.x;
    last_odom_time_ = steady_clock_.now();
    has_odometry_ = true;
  }

  void PublishStop(const std::string & reason)
  {
    publisher_->publish(geometry_msgs::msg::Twist{});
    previous_speed_command_mps_ = 0.0;
    previous_steering_angle_rad_ = 0.0;
    if (reason != last_reported_state_) {
      RCLCPP_WARN(get_logger(), "Publishing stop: %s", reason.c_str());
      last_reported_state_ = reason;
    }
  }

  void PublishCommand()
  {
    const auto now = steady_clock_.now();
    const float64 dt_sec = ClampValue(
      (now - last_control_time_).seconds(), 0.001, 0.10);
    last_control_time_ = now;

    PlanningLane lane;
    float64 actual_speed_mps = 0.0;
    rclcpp::Time lane_time(0, 0, RCL_STEADY_TIME);
    rclcpp::Time odom_time(0, 0, RCL_STEADY_TIME);
    bool has_lane = false;
    bool has_odometry = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      lane = latest_lane_;
      actual_speed_mps = actual_speed_mps_;
      lane_time = last_lane_time_;
      odom_time = last_odom_time_;
      has_lane = has_lane_;
      has_odometry = has_odometry_;
    }

    if (!enable_motion_) {
      PublishStop("motion disabled");
      return;
    }
    if (!has_lane) {
      PublishStop("waiting for lane result");
      return;
    }
    if ((now - lane_time).seconds() > input_timeout_sec_) {
      PublishStop("lane result stale");
      return;
    }
    if (!has_odometry) {
      PublishStop("waiting for odometry");
      return;
    }
    if ((now - odom_time).seconds() > odom_timeout_sec_) {
      PublishStop("odometry stale");
      return;
    }

    const ControlCommand command = AdvancedStanleyControl(
      lane, actual_speed_mps, previous_speed_command_mps_,
      previous_steering_angle_rad_, dt_sec, parameters_);
    if (!command.valid()) {
      PublishStop(std::string(ControlStatusMessage(command.status)));
      return;
    }

    geometry_msgs::msg::Twist message;
    message.linear.x = command.linear_velocity_mps;
    message.angular.z = command.angular_velocity_rps;
    publisher_->publish(message);
    previous_speed_command_mps_ = command.linear_velocity_mps;
    previous_steering_angle_rad_ = command.steering_angle_rad;

    if (last_reported_state_ != "tracking") {
      RCLCPP_INFO(
        get_logger(),
        "Tracking lane: seq=%llu confidence=%.2f cte=%.3fm heading=%.3frad "
        "ld=%.3fm target=(%.3f, %.3f)m",
        static_cast<unsigned long long>(lane.frame_sequence), lane.confidence,
        command.cross_track_error_m, command.heading_error_rad,
        command.lookahead_distance_m, command.target_point.x, command.target_point.y);
      last_reported_state_ = "tracking";
    }
  }

  ControlParameters parameters_;
  bool enable_motion_{false};
  float64 input_timeout_sec_{0.5};
  float64 odom_timeout_sec_{0.5};

  rclcpp::Clock steady_clock_;
  rclcpp::Subscription<amet_msgs::msg::PlanningLaneResult>::SharedPtr lane_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex state_mutex_;
  PlanningLane latest_lane_;
  float64 actual_speed_mps_{0.0};
  uint64 last_frame_sequence_{0};
  rclcpp::Time last_lane_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_odom_time_{0, 0, RCL_STEADY_TIME};
  bool has_lane_{false};
  bool has_odometry_{false};

  rclcpp::Time last_control_time_{0, 0, RCL_STEADY_TIME};
  float64 previous_speed_command_mps_{0.0};
  float64 previous_steering_angle_rad_{0.0};
  std::string last_reported_state_;
};

}  // namespace amet_control

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<amet_control::ControlNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("amet_control"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
