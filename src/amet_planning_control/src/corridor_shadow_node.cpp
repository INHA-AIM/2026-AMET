#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "Corridor/corridor.hpp"
#include "amet_msgs/msg/obstacle_array.hpp"
#include "amet_msgs/msg/road_corridor.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

class CorridorShadowNode final : public rclcpp::Node
{
public:
  CorridorShadowNode() : Node("amet_corridor_control_shadow"), steady_clock_(RCL_STEADY_TIME)
  {
    const auto corridor_topic = declare_parameter<std::string>(
      "corridor_topic", "/amet/perception/road_corridor");
    const auto obstacle_topic = declare_parameter<std::string>("obstacle_topic", "/obstacles");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odom");
    const auto surface_topic = declare_parameter<std::string>(
      "surface_output_topic", "/amet/control/cmd_vel_surface_shadow");
    const auto corridor_output_topic = declare_parameter<std::string>(
      "corridor_output_topic", "/amet/control/cmd_vel_corridor_shadow");
    if (surface_topic == "/cmd_vel" || corridor_output_topic == "/cmd_vel") {
      throw std::invalid_argument("shadow node refuses to publish /cmd_vel");
    }
    const float64 rate = declare_parameter<float64>("publish_rate_hz", 20.0);
    slow_age_sec_ = declare_parameter<float64>("input_slow_age_sec", 0.10);
    stop_age_sec_ = declare_parameter<float64>("input_stop_age_sec", 0.20);
    obstacle_latch_release_sec_ = declare_parameter<float64>(
      "obstacle_latch_release_sec", 0.30);
    odom_jump_m_ = declare_parameter<float64>("odom_jump_reset_m", 0.50);

    auto & p = parameters_;
    p.wheelbase_m = declare_parameter<float64>("wheelbase_m", 0.18);
    p.cruise_speed_mps = declare_parameter<float64>("cruise_speed_mps", 0.30);
    p.maximum_steering_angle_rad = declare_parameter<float64>("maximum_steering_angle_rad", 0.3490658504);
    p.maximum_steering_rate_rps = declare_parameter<float64>("maximum_steering_rate_rps", 10.471975512);
    p.maximum_yaw_rate_rps = declare_parameter<float64>("maximum_yaw_rate_rps", 0.80);
    p.maximum_lateral_acceleration_mps2 = declare_parameter<float64>("maximum_lateral_acceleration_mps2", 0.40);
    p.maximum_acceleration_mps2 = declare_parameter<float64>("maximum_acceleration_mps2", 0.25);
    p.maximum_deceleration_mps2 = declare_parameter<float64>("maximum_deceleration_mps2", 0.50);
    p.maximum_curvature_m_inv = declare_parameter<float64>("maximum_curvature_m_inv", 1.80);
    p.vehicle_radius_m = declare_parameter<float64>("vehicle_radius_m", 0.17);
    p.boundary_margin_m = declare_parameter<float64>("boundary_margin_m", 0.02);
    p.maximum_terminal_offset_m = declare_parameter<float64>("maximum_terminal_offset_m", 0.18);
    p.obstacle_reaction_time_sec = declare_parameter<float64>("obstacle_reaction_time_sec", 0.80);
    p.obstacle_detection_min_m = declare_parameter<float64>("obstacle_detection_min_m", 0.45);
    p.obstacle_detection_max_m = declare_parameter<float64>("obstacle_detection_max_m", 1.30);
    p.obstacle_braking_deceleration_mps2 = declare_parameter<float64>("obstacle_braking_deceleration_mps2", 0.50);
    p.previous_offset_weight = declare_parameter<float64>("previous_offset_weight", 2.0);
    p.potential_field_weight = declare_parameter<float64>("potential_field_weight", 0.002);
    p.degraded_maximum_speed_mps = declare_parameter<float64>("degraded_maximum_speed_mps", 0.15);
    ValidateCorridorParameters(p);
    if (rate <= 0.0 || slow_age_sec_ <= 0.0 || stop_age_sec_ <= slow_age_sec_ ||
      obstacle_latch_release_sec_ <= 0.0 || odom_jump_m_ <= 0.0) {
      throw std::invalid_argument("invalid shadow timing parameter");
    }

    const auto reliable_one = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    surface_publisher_ = create_publisher<geometry_msgs::msg::Twist>(surface_topic, reliable_one);
    corridor_publisher_ = create_publisher<geometry_msgs::msg::Twist>(corridor_output_topic, reliable_one);
    diagnostics_publisher_ = create_publisher<std_msgs::msg::String>("~/diagnostics", 5);
    corridor_subscription_ = create_subscription<amet_msgs::msg::RoadCorridor>(
      corridor_topic, reliable_one,
      std::bind(&CorridorShadowNode::OnCorridor, this, std::placeholders::_1));
    obstacle_subscription_ = create_subscription<amet_msgs::msg::ObstacleArray>(
      obstacle_topic, reliable_one,
      std::bind(&CorridorShadowNode::OnObstacles, this, std::placeholders::_1));
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SensorDataQoS(),
      std::bind(&CorridorShadowNode::OnOdometry, this, std::placeholders::_1));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<float64>(1.0 / rate)),
      std::bind(&CorridorShadowNode::Run, this));
    last_run_time_ = steady_clock_.now();
    last_relevant_obstacle_time_ = steady_clock_.now();
    RCLCPP_WARN(get_logger(),
      "Shadow-only corridor controller: corridor=%s surface=%s bezier=%s (never /cmd_vel)",
      corridor_topic.c_str(), surface_topic.c_str(), corridor_output_topic.c_str());
  }

private:
  void ResetPersistentState()
  {
    previous_surface_speed_ = previous_surface_steering_ = 0.0;
    previous_corridor_speed_ = previous_corridor_steering_ = 0.0;
    previous_offset_m_ = 0.0;
    latched_direction_ = 0;
  }

  void OnCorridor(const amet_msgs::msg::RoadCorridor::SharedPtr message)
  {
    if (message->header.frame_id != "base_link") return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (has_corridor_ && message->frame_sequence <= corridor_.frame_sequence) {
      reset_pending_ = true;
    }
    corridor_ = *message;
    corridor_time_ = steady_clock_.now();
    has_corridor_ = true;
  }

  void OnObstacles(const amet_msgs::msg::ObstacleArray::SharedPtr message)
  {
    if (!message->header.frame_id.empty() && message->header.frame_id != "base_link") return;
    std::lock_guard<std::mutex> lock(mutex_);
    obstacles_.clear();
    bool relevant = false;
    for (std::size_t i = 0U; i < message->obstacles.size(); ++i) {
      const auto & item = message->obstacles[i];
      if (!IsFinite(item.x) || !IsFinite(item.y) || !IsFinite(item.radius) || item.radius < 0.0) continue;
      obstacles_.push_back({i, item.x, item.y, item.radius});
      relevant = relevant || item.x >= -0.15;
    }
    obstacle_time_ = steady_clock_.now();
    if (relevant) last_relevant_obstacle_time_ = obstacle_time_;
    all_obstacles_behind_ = !obstacles_.empty() && !relevant;
    has_obstacles_ = true;
  }

  void OnOdometry(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const Point2D position{message->pose.pose.position.x, message->pose.pose.position.y};
    if (has_odom_ && std::hypot(position.x - odom_position_.x, position.y - odom_position_.y) > odom_jump_m_) {
      reset_pending_ = true;
    }
    odom_position_ = position;
    measured_speed_mps_ = message->twist.twist.linear.x;
    odom_time_ = steady_clock_.now();
    has_odom_ = true;
  }

  void PublishStop(const std::string & reason)
  {
    surface_publisher_->publish(geometry_msgs::msg::Twist{});
    corridor_publisher_->publish(geometry_msgs::msg::Twist{});
    ResetPersistentState();
    PublishDiagnostics(reason, nullptr, 0.0);
  }

  static geometry_msgs::msg::Twist ToTwist(const ControlCommand & command)
  {
    geometry_msgs::msg::Twist output;
    output.linear.x = command.linear_velocity_mps;
    output.angular.z = command.angular_velocity_rps;
    return output;
  }

  void PublishDiagnostics(const std::string & state, const CorridorPlan * plan, float64 input_age)
  {
    if (state == last_state_ && diagnostic_counter_++ % 20U != 0U) return;
    std::ostringstream stream;
    stream << "{\"state\":\"" << state << "\",\"input_age_ms\":" << input_age * 1000.0
           << ",\"latch\":" << latched_direction_;
    if (plan != nullptr) {
      stream << ",\"candidate_count\":" << plan->candidates.size()
             << ",\"detect_range_m\":" << plan->obstacle_detection_range_m
             << ",\"selected_offset_m\":" << plan->selected.terminal_offset_m
             << ",\"max_curvature\":" << plan->selected.maximum_curvature_m_inv;
    }
    stream << "}";
    std_msgs::msg::String message;
    message.data = stream.str();
    diagnostics_publisher_->publish(message);
    last_state_ = state;
  }

  void Run()
  {
    const auto now = steady_clock_.now();
    const float64 dt = ClampValue((now - last_run_time_).seconds(), 0.001, 0.10);
    last_run_time_ = now;
    amet_msgs::msg::RoadCorridor corridor_message;
    std::vector<Obstacle2D> obstacles;
    float64 measured_speed = 0.0;
    rclcpp::Time corridor_time(0, 0, RCL_STEADY_TIME), obstacle_time(0, 0, RCL_STEADY_TIME),
      odom_time(0, 0, RCL_STEADY_TIME), relevant_time(0, 0, RCL_STEADY_TIME);
    bool ready_corridor, ready_obstacles, ready_odom, reset, all_obstacles_behind;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      corridor_message = corridor_; obstacles = obstacles_; measured_speed = measured_speed_mps_;
      corridor_time = corridor_time_; obstacle_time = obstacle_time_; odom_time = odom_time_;
      relevant_time = last_relevant_obstacle_time_;
      ready_corridor = has_corridor_; ready_obstacles = has_obstacles_; ready_odom = has_odom_;
      all_obstacles_behind = all_obstacles_behind_;
      reset = reset_pending_; reset_pending_ = false;
    }
    if (reset) ResetPersistentState();
    if (!ready_corridor || !ready_obstacles || !ready_odom) return PublishStop("input missing");
    const float64 corridor_age = (now - corridor_time).seconds();
    const float64 obstacle_age = (now - obstacle_time).seconds();
    const float64 odom_age = (now - odom_time).seconds();
    const float64 input_age = std::max({corridor_age, obstacle_age, odom_age});
    if (input_age > stop_age_sec_) return PublishStop("input stale");
    if (all_obstacles_behind ||
      (now - relevant_time).seconds() > obstacle_latch_release_sec_) latched_direction_ = 0;

    if (corridor_message.surface_target_valid) {
      const Point2D target{corridor_message.surface_target.x, corridor_message.surface_target.y};
      auto surface = SurfaceTargetControl(target, previous_surface_speed_,
        previous_surface_steering_, dt, parameters_);
      if (surface.valid()) {
        if (input_age > slow_age_sec_) surface.linear_velocity_mps *=
          ClampValue((stop_age_sec_ - input_age) / (stop_age_sec_ - slow_age_sec_), 0.0, 1.0);
        surface_publisher_->publish(ToTwist(surface));
        previous_surface_speed_ = surface.linear_velocity_mps;
        previous_surface_steering_ = surface.steering_angle_rad;
      } else {
        surface_publisher_->publish(geometry_msgs::msg::Twist{});
      }
    } else {
      surface_publisher_->publish(geometry_msgs::msg::Twist{});
    }

    if (!corridor_message.valid || corridor_message.point_count < 4U) {
      corridor_publisher_->publish(geometry_msgs::msg::Twist{});
      previous_corridor_speed_ = previous_corridor_steering_ = previous_offset_m_ = 0.0;
      return PublishDiagnostics("corridor invalid", nullptr, input_age);
    }
    std::vector<CorridorSample> samples;
    const std::size_t count = std::min<std::size_t>(corridor_message.point_count, 6U);
    samples.reserve(count);
    for (std::size_t i = 0U; i < count; ++i) {
      samples.push_back({
        {corridor_message.center_points[i].x, corridor_message.center_points[i].y},
        corridor_message.left_clearance_m[i], corridor_message.right_clearance_m[i]});
    }
    CorridorParameters active_parameters = parameters_;
    if (input_age > slow_age_sec_) active_parameters.cruise_speed_mps *=
      ClampValue((stop_age_sec_ - input_age) / (stop_age_sec_ - slow_age_sec_), 0.0, 1.0);
    const auto plan = PlanRoadCorridor(samples, obstacles, measured_speed,
      previous_offset_m_, latched_direction_, active_parameters);
    if (!plan.valid()) {
      corridor_publisher_->publish(geometry_msgs::msg::Twist{});
      previous_corridor_speed_ = previous_corridor_steering_ = 0.0;
      return PublishDiagnostics(std::string(CorridorPlanStatusMessage(plan.status)), &plan, input_age);
    }
    const bool relevant_obstacle = std::any_of(obstacles.begin(), obstacles.end(), [&](const Obstacle2D & item) {
        return item.x >= -0.15 && std::hypot(item.x, item.y) <= plan.obstacle_detection_range_m;
      });
    if (relevant_obstacle && std::abs(plan.selected.terminal_offset_m) > 1.0e-3) {
      latched_direction_ = plan.selected.terminal_offset_m > 0.0 ? 1 : -1;
    }
    const bool degraded =
      (corridor_message.source_flags & amet_msgs::msg::RoadCorridor::SOURCE_CV_FALLBACK) != 0U ||
      (corridor_message.source_flags & amet_msgs::msg::RoadCorridor::SOURCE_YELLOW) == 0U;
    auto command = AdaptivePurePursuit(plan.selected, measured_speed,
      previous_corridor_speed_, previous_corridor_steering_, dt, degraded, active_parameters);
    if (!command.valid()) return PublishStop("controller invalid");
    corridor_publisher_->publish(ToTwist(command));
    previous_corridor_speed_ = command.linear_velocity_mps;
    previous_corridor_steering_ = command.steering_angle_rad;
    previous_offset_m_ = plan.selected.terminal_offset_m;
    PublishDiagnostics("tracking shadow", &plan, input_age);
  }

  CorridorParameters parameters_;
  float64 slow_age_sec_{0.10}, stop_age_sec_{0.20};
  float64 obstacle_latch_release_sec_{0.30}, odom_jump_m_{0.50};
  rclcpp::Clock steady_clock_;
  std::mutex mutex_;
  amet_msgs::msg::RoadCorridor corridor_;
  std::vector<Obstacle2D> obstacles_;
  Point2D odom_position_;
  float64 measured_speed_mps_{0.0};
  bool has_corridor_{false}, has_obstacles_{false}, has_odom_{false}, reset_pending_{false};
  bool all_obstacles_behind_{false};
  rclcpp::Time corridor_time_{0, 0, RCL_STEADY_TIME}, obstacle_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time odom_time_{0, 0, RCL_STEADY_TIME}, last_run_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_relevant_obstacle_time_{0, 0, RCL_STEADY_TIME};
  float64 previous_surface_speed_{0.0}, previous_surface_steering_{0.0};
  float64 previous_corridor_speed_{0.0}, previous_corridor_steering_{0.0};
  float64 previous_offset_m_{0.0};
  int latched_direction_{0};
  std::string last_state_;
  std::size_t diagnostic_counter_{0U};
  rclcpp::Subscription<amet_msgs::msg::RoadCorridor>::SharedPtr corridor_subscription_;
  rclcpp::Subscription<amet_msgs::msg::ObstacleArray>::SharedPtr obstacle_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr surface_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr corridor_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<CorridorShadowNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("amet_corridor_control_shadow"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
