#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "Control/control.hpp"
#include "Planning/planning.hpp"
#include "amet_msgs/msg/obstacle_array.hpp"
#include "amet_msgs/msg/planning_lane_result.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std;

class ControlNode final : public rclcpp::Node
{
public:
  ControlNode() : Node("amet_planning_control"), steady_clock_(RCL_STEADY_TIME)
  {
    const auto lane_topic = declare_parameter<std::string>("input_topic", "/amet/perception/planning_lane");
    const auto obstacle_topic = declare_parameter<std::string>("obstacle_topic", "/obstacles");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odom");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/cmd_vel");
    const auto planning_debug_topic = declare_parameter<std::string>(
      "planning_debug_topic", "/amet/planning/debug_markers");
    publish_planning_debug_ = declare_parameter<bool>("publish_planning_debug", true);
    const float64 rate = declare_parameter<float64>("publish_rate_hz", 20.0);
    input_timeout_sec_ = declare_parameter<float64>("input_timeout_sec", 0.5);
    obstacle_timeout_sec_ = declare_parameter<float64>("obstacle_timeout_sec", 0.5);
    odom_timeout_sec_ = declare_parameter<float64>("odom_timeout_sec", 0.5);
    enable_motion_ = declare_parameter<bool>("enable_motion", false);
    require_green_start_ = declare_parameter<bool>("require_green_start", true);
    const auto start_signal_topic = declare_parameter<std::string>(
      "start_signal_topic", "/traffic_light/green_flag");
    start_gate_ = StartGate(require_green_start_);

    const int candidate_count = declare_parameter<int>("candidate_path_count", 11);
    if (candidate_count < 1) throw std::invalid_argument("candidate_path_count must be positive");
    planning_parameters_.candidate_path_count = static_cast<std::size_t>(candidate_count);
    planning_parameters_.lateral_sample_spacing_m = declare_parameter<float64>("lateral_sample_spacing_m", 0.06);
    planning_parameters_.planning_horizon_m = declare_parameter<float64>("planning_horizon_m", 1.20);
    planning_parameters_.path_sample_spacing_m = declare_parameter<float64>("path_sample_spacing_m", 0.04);
    planning_parameters_.center_offset_weight = declare_parameter<float64>("center_offset_weight", 1.0);
    planning_parameters_.smoothness_weight = declare_parameter<float64>("smoothness_weight", 0.15);
    planning_parameters_.drivable_area_weight = declare_parameter<float64>("drivable_area_weight", 5.0);
    planning_parameters_.obstacle_collision_weight = declare_parameter<float64>("obstacle_collision_weight", 100.0);
    planning_parameters_.boundary_overrun_m = declare_parameter<float64>("boundary_overrun_m", 0.04);
    planning_parameters_.avoidance_direction_weight = declare_parameter<float64>("avoidance_direction_weight", 2.0);
    planning_parameters_.obstacle_path_influence_m = declare_parameter<float64>("obstacle_path_influence_m", 0.25);
    planning_parameters_.obstacle_preparation_distance_m = declare_parameter<float64>("obstacle_preparation_distance_m", 0.15);
    planning_parameters_.minimum_lateral_shift_length_m = declare_parameter<float64>("minimum_lateral_shift_length_m", 0.40);
    planning_parameters_.long_preview_horizon_m = declare_parameter<float64>("long_preview_horizon_m", 1.80);
    const int preview_cost_spread_candidates = declare_parameter<int>("preview_cost_spread_candidates", 2);
    if (preview_cost_spread_candidates < 0) throw std::invalid_argument("preview_cost_spread_candidates must be non-negative");
    planning_parameters_.preview_cost_spread_candidates = static_cast<std::size_t>(preview_cost_spread_candidates);
    planning_parameters_.preview_cost_spread_decay = declare_parameter<float64>("preview_cost_spread_decay", 0.65);
    avoidance_direction_hold_sec_ = declare_parameter<float64>("avoidance_direction_hold_sec", 0.80);
    corner_preview_distance_m_ = declare_parameter<float64>("corner_preview_distance_m", 1.80);
    const float64 corner_preview_min_angle_deg = declare_parameter<float64>(
      "corner_preview_min_angle_deg", 60.0);
    corner_preview_min_heading_change_rad_ = corner_preview_min_angle_deg * c_PI / 180.0;
    corner_preview_hold_sec_ = declare_parameter<float64>("corner_preview_hold_sec", 0.90);
    obstacle_slow_distance_m_ = declare_parameter<float64>("obstacle_slow_distance_m", 1.50);
    obstacle_slow_speed_mps_ = declare_parameter<float64>("obstacle_slow_speed_mps", 0.15);

    reverse_recovery_enabled_ = declare_parameter<bool>("reverse_recovery.enabled", true);
    reverse_recovery_confirmation_frames_ = declare_parameter<int>(
      "reverse_recovery.confirmation_frames", 4);
    reverse_recovery_speed_mps_ = declare_parameter<float64>(
      "reverse_recovery.speed_mps", 0.05);
    reverse_recovery_distance_m_ = declare_parameter<float64>(
      "reverse_recovery.distance_m", 0.08);
    const float64 reverse_recovery_steering_deg = declare_parameter<float64>(
      "reverse_recovery.steering_angle_deg", -5.0);
    reverse_recovery_steering_angle_rad_ = reverse_recovery_steering_deg * c_PI / 180.0;
    reverse_recovery_max_attempts_ = declare_parameter<int>(
      "reverse_recovery.maximum_attempts", 1);
    reverse_recovery_restart_speed_mps_ = declare_parameter<float64>(
      "reverse_recovery.restart_speed_mps", 0.08);
    reverse_recovery_restart_duration_sec_ = declare_parameter<float64>(
      "reverse_recovery.restart_duration_sec", 1.0);

    control_parameters_.wheelbase_m = declare_parameter<float64>("wheelbase_m", 0.18);
    control_parameters_.control_point_offset_m = declare_parameter<float64>("control_point_offset_m", 0.0);
    control_parameters_.cruise_speed_mps = declare_parameter<float64>("cruise_speed_mps", 0.10);
    control_parameters_.corner_speed_mps = declare_parameter<float64>("corner_speed_mps", 0.06);
    control_parameters_.corner_slow_distance_m = declare_parameter<float64>("corner_slow_distance_m", 0.65);
    control_parameters_.lookahead_min_m = declare_parameter<float64>("lookahead_min_m", 0.12);
    control_parameters_.lookahead_max_m = declare_parameter<float64>("lookahead_max_m", 0.40);
    control_parameters_.lookahead_speed_gain_sec = declare_parameter<float64>("lookahead_speed_gain_sec", 1.0);
    control_parameters_.corner_lookahead_m = declare_parameter<float64>("corner_lookahead_m", 0.06);
    control_parameters_.minimum_confidence = declare_parameter<float64>("minimum_confidence", 0.50);
    control_parameters_.stanley_gain_low_speed = declare_parameter<float64>("stanley_gain_low_speed", 1.4);
    control_parameters_.stanley_gain_high_speed = declare_parameter<float64>("stanley_gain_high_speed", 0.1);
    control_parameters_.gain_speed_min_mps = declare_parameter<float64>("gain_speed_min_mps", 0.0);
    control_parameters_.gain_speed_max_mps = declare_parameter<float64>("gain_speed_max_mps", 1.0);
    control_parameters_.stanley_softening_mps = declare_parameter<float64>("stanley_softening_mps", 0.3);
    control_parameters_.maximum_speed_mps = declare_parameter<float64>("maximum_speed_mps", 0.30);
    control_parameters_.maximum_steering_angle_rad = declare_parameter<float64>("maximum_steering_angle_rad", 0.3490658504);
    control_parameters_.maximum_steering_rate_rps = declare_parameter<float64>("maximum_steering_rate_rps", 10.471975512);
    control_parameters_.maximum_yaw_rate_rps = declare_parameter<float64>("maximum_yaw_rate_rps", 0.80);
    control_parameters_.maximum_lateral_acceleration_mps2 = declare_parameter<float64>("maximum_lateral_acceleration_mps2", 0.40);
    control_parameters_.maximum_acceleration_mps2 = declare_parameter<float64>("maximum_acceleration_mps2", 0.25);
    control_parameters_.maximum_deceleration_mps2 = declare_parameter<float64>("maximum_deceleration_mps2", 0.50);

    if (!IsFinite(rate) || rate <= 0.0 || input_timeout_sec_ <= 0.0 ||
      obstacle_timeout_sec_ <= 0.0 || odom_timeout_sec_ <= 0.0 ||
      !IsFinite(avoidance_direction_hold_sec_) || avoidance_direction_hold_sec_ < 0.0 ||
      !IsFinite(corner_preview_distance_m_) || corner_preview_distance_m_ <= 0.0 ||
      !IsFinite(corner_preview_min_heading_change_rad_) ||
      corner_preview_min_heading_change_rad_ <= 0.0 || corner_preview_min_heading_change_rad_ > c_PI ||
      !IsFinite(corner_preview_hold_sec_) || corner_preview_hold_sec_ < 0.0 ||
      !IsFinite(obstacle_slow_distance_m_) || obstacle_slow_distance_m_ <= 0.0 ||
      !IsFinite(obstacle_slow_speed_mps_) || obstacle_slow_speed_mps_ <= 0.0 ||
      obstacle_slow_speed_mps_ > control_parameters_.maximum_speed_mps ||
      reverse_recovery_confirmation_frames_ < 1 ||
      !IsFinite(reverse_recovery_speed_mps_) || reverse_recovery_speed_mps_ <= 0.0 ||
      !IsFinite(reverse_recovery_distance_m_) || reverse_recovery_distance_m_ <= 0.0 ||
      !IsFinite(reverse_recovery_steering_angle_rad_) ||
      std::abs(reverse_recovery_steering_angle_rad_) > control_parameters_.maximum_steering_angle_rad ||
      reverse_recovery_max_attempts_ < 1 ||
      !IsFinite(reverse_recovery_restart_speed_mps_) ||
      reverse_recovery_restart_speed_mps_ <= 0.0 ||
      reverse_recovery_restart_speed_mps_ > control_parameters_.maximum_speed_mps ||
      !IsFinite(reverse_recovery_restart_duration_sec_) ||
      reverse_recovery_restart_duration_sec_ < 0.0)
    {
      throw std::invalid_argument("invalid preview or reverse recovery parameter");
    }
    ValidatePlanningParameters(planning_parameters_);
    ValidateControlParameters(control_parameters_);

    publisher_ = create_publisher<geometry_msgs::msg::Twist>(output_topic, rclcpp::QoS(10).reliable());
    if (publish_planning_debug_) {
      planning_debug_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        planning_debug_topic, 10);
    }
    lane_subscription_ = create_subscription<amet_msgs::msg::PlanningLaneResult>(
      lane_topic, rclcpp::QoS(1).reliable(), std::bind(&ControlNode::OnLane, this, std::placeholders::_1));
    obstacle_subscription_ = create_subscription<amet_msgs::msg::ObstacleArray>(
      obstacle_topic, rclcpp::QoS(10).reliable(), std::bind(&ControlNode::OnObstacles, this, std::placeholders::_1));
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SensorDataQoS(), std::bind(&ControlNode::OnOdometry, this, std::placeholders::_1));
    start_signal_subscription_ = create_subscription<std_msgs::msg::Bool>(
      start_signal_topic, rclcpp::QoS(1).reliable().transient_local(),
      std::bind(&ControlNode::OnStartSignal, this, std::placeholders::_1));
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<float64>(1.0 / rate)), std::bind(&ControlNode::RunPlanningAndControl, this));
    last_control_time_ = steady_clock_.now();
    RCLCPP_WARN(get_logger(),
      "Integrated planning+Advanced Stanley %s; lane=%s obstacles=%s output=%s start_gate=%s topic=%s",
      enable_motion_ ? "ENABLED" : "DISABLED", lane_topic.c_str(), obstacle_topic.c_str(),
      output_topic.c_str(), require_green_start_ ? "WAITING" : "BYPASSED",
      start_signal_topic.c_str());
  }

private:
  // 최신 인지 웨이포인트를 공용 주행 상태 구조체에 저장한다.
  void OnLane(const amet_msgs::msg::PlanningLaneResult::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    auto & perceived = state_.perceived_lanes;
    perceived.drivable_grid.resolution_m = message->drivable_resolution_m;
    perceived.drivable_grid.x_min_m = message->drivable_x_min_m;
    perceived.drivable_grid.y_min_m = message->drivable_y_min_m;
    perceived.drivable_grid.width = message->drivable_width;
    perceived.drivable_grid.height = message->drivable_height;
    perceived.drivable_grid.data.assign(
      message->drivable_data.begin(), message->drivable_data.end());

    auto copy_path = [&](PlanningLane & target, bool valid, float64 heading, const auto & path) {
        target = PlanningLane{};
        target.valid = valid;
        target.frame_sequence = message->frame_sequence;
        target.heading_rad = heading;
        target.path.reserve(path.size());
        for (const auto & point : path) target.path.push_back({point.x, point.y});
      };

    copy_path(perceived.yellow, message->valid, message->heading_rad, message->path);
    perceived.yellow.confidence = message->confidence;
    perceived.yellow.has_corner = message->has_corner;
    perceived.yellow.distance_to_corner_m = message->distance_to_corner_m;
    copy_path(perceived.white_left, message->white_left_valid,
      message->white_left_heading_rad, message->white_left_path);
    copy_path(perceived.white_center, message->white_center_valid,
      message->white_center_heading_rad, message->white_center_path);
    copy_path(perceived.white_line1, message->white_line1_valid,
      message->white_line1_heading_rad, message->white_line1_path);
    copy_path(perceived.white_line2, message->white_line2_valid,
      message->white_line2_heading_rad, message->white_line2_path);
    copy_path(perceived.white_right, message->white_right_valid,
      message->white_right_heading_rad, message->white_right_path);
    last_lane_time_ = steady_clock_.now(); has_lane_ = true;
  }

  // base_link 장애물 원 목록을 공용 주행 상태 구조체에 저장한다.
  void OnObstacles(const amet_msgs::msg::ObstacleArray::SharedPtr message)
  {
    if (!message->header.frame_id.empty() && message->header.frame_id != "base_link") return;
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.obstacles.clear();
    for (std::size_t i = 0; i < message->obstacles.size(); ++i) {
      const auto & o = message->obstacles[i];
      state_.obstacles.push_back({i, o.x, o.y, o.radius});
    }
    last_obstacle_time_ = steady_clock_.now(); has_obstacles_ = true;
  }

  // GREEN true를 한 번 받으면 이후 false를 무시하고 출발 허가를 유지한다.
  void OnStartSignal(const std_msgs::msg::Bool::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const bool was_released = start_gate_.released();
    start_gate_.Update(message->data);
    if (!was_released && start_gate_.released()) {
      RCLCPP_INFO(get_logger(), "Confirmed GREEN start signal received; motion gate released");
    }
  }

  // 실측 종방향 속도를 공용 주행 상태 구조체에 저장한다.
  void OnOdometry(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.measured_speed_mps = message->twist.twist.linear.x;
    last_odom_time_ = steady_clock_.now(); has_odometry_ = true;
  }

  // 안전 조건이 깨졌을 때 영속 상태를 초기화하고 0 속도 명령을 보낸다.
  void PublishStop(const std::string & reason)
  {
    publisher_->publish(geometry_msgs::msg::Twist{});
    previous_speed_command_mps_ = 0.0; previous_steering_angle_rad_ = 0.0;
    if (reason != last_reported_state_) {RCLCPP_WARN(get_logger(), "Publishing stop: %s", reason.c_str()); last_reported_state_ = reason;}
  }

  // 계산된 제어값을 공식 /cmd_vel Twist 메시지로 변환해 전송한다.
  void PublishMotionCommand(const ControlCommand & command)
  {
    geometry_msgs::msg::Twist message;
    message.linear.x = command.linear_velocity_mps;
    message.angular.z = command.angular_velocity_rps;
    publisher_->publish(message);
  }

  // 모든 후보가 막힌 교착 상태에서 지정된 짧은 거리만큼 저속 후진한다.
  void PublishReverseRecovery()
  {
    geometry_msgs::msg::Twist message;
    message.linear.x = -reverse_recovery_speed_mps_;
    message.angular.z = ClampValue(
      BicycleYawRate(message.linear.x, reverse_recovery_steering_angle_rad_,
      control_parameters_.wheelbase_m),
      -control_parameters_.maximum_yaw_rate_rps,
      control_parameters_.maximum_yaw_rate_rps);
    publisher_->publish(message);
    previous_speed_command_mps_ = 0.0;
    previous_steering_angle_rad_ = reverse_recovery_steering_angle_rad_;
    if (last_reported_state_ != "reverse recovery") {
      RCLCPP_WARN(
        get_logger(), "Reverse recovery: speed=-%.3fm/s distance=%.3fm steering=%.1fdeg",
        reverse_recovery_speed_mps_, reverse_recovery_distance_m_,
        reverse_recovery_steering_angle_rad_ * 180.0 / c_PI);
      last_reported_state_ = "reverse recovery";
    }
  }

  // 안전 조건과 재시도 횟수를 확인한 뒤 짧은 후진 복구를 시작한다.
  bool BeginReverseRecovery(const rclcpp::Time & now, bool start_released)
  {
    if (!reverse_recovery_enabled_ ||
      reverse_recovery_attempts_ >= reverse_recovery_max_attempts_ ||
      !enable_motion_ || !start_released)
    {
      return false;
    }
    reverse_recovery_active_ = true;
    reverse_recovery_start_time_ = now;
    ++reverse_recovery_attempts_;
    PublishReverseRecovery();
    return true;
  }

  // 기준·후보·폐기·선택 경로를 base_link 버드아이뷰용 RViz 마커로 발행한다.
  void PublishPlanningDebug(
    const PlanningLane & reference, const PlanningResult & plan,
    const PlanningResult * long_preview)
  {
    if (!planning_debug_publisher_) return;
    visualization_msgs::msg::MarkerArray message;
    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = "base_link"; clear.header.stamp = get_clock()->now();
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    message.markers.push_back(clear);

    auto add_path = [&](const vector<Point2D> & path, const string & marker_namespace,
      int id, float r, float g, float b, float width, float z)
      {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "base_link"; marker.header.stamp = clear.header.stamp;
        marker.ns = marker_namespace; marker.id = id;
        marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0; marker.scale.x = width;
        marker.color.r = r; marker.color.g = g; marker.color.b = b; marker.color.a = 1.0F;
        for (const auto & point : path) {
          geometry_msgs::msg::Point visual_point;
          visual_point.x = point.x; visual_point.y = point.y; visual_point.z = z;
          marker.points.push_back(visual_point);
        }
        message.markers.push_back(marker);
      };

    add_path(reference.path, "01_reference_lane", 0, 1.0F, 0.85F, 0.0F, 0.018F, 0.02F);
    if (long_preview != nullptr) {
      for (size_t index = 0; index < long_preview->candidates.size(); ++index) {
        add_path(long_preview->candidates[index].path, "02_long_preview_orange",
          static_cast<int>(index), 1.0F, 0.55F, 0.0F, 0.010F, 0.025F);
      }
    }
    for (size_t index = 0; index < plan.candidates.size(); ++index) {
      const auto & candidate = plan.candidates[index];
      if (candidate.collision || candidate.boundary_violation) {
        add_path(candidate.path, "02_rejected_gray", static_cast<int>(index),
          0.55F, 0.55F, 0.55F, 0.012F, 0.03F);
      } else {
        add_path(candidate.path, "03_safe_green", static_cast<int>(index),
          0.0F, 0.85F, 0.20F, 0.012F, 0.03F);
      }
    }
    if (plan.valid()) {
      add_path(plan.selected_lane.path, "04_selected_red", 0,
        1.0F, 0.05F, 0.05F, 0.035F, 0.05F);
    }
    planning_debug_publisher_->publish(message);
  }

  // 한 타이머 주기에서 후보 경로 선택과 경로 추종을 메모리 내부 함수 호출로 연속 실행한다.
  void RunPlanningAndControl()
  {
    const auto now = steady_clock_.now();
    const float64 dt = ClampValue((now - last_control_time_).seconds(), 0.001, 0.10);
    last_control_time_ = now;
    SharedDrivingState snapshot;
    rclcpp::Time lane_time(0, 0, RCL_STEADY_TIME), obstacle_time(0, 0, RCL_STEADY_TIME), odom_time(0, 0, RCL_STEADY_TIME);
    bool lane_ready, obstacles_ready, odom_ready, start_released;
    {std::lock_guard<std::mutex> lock(state_mutex_); snapshot = state_; lane_time = last_lane_time_; obstacle_time = last_obstacle_time_; odom_time = last_odom_time_; lane_ready = has_lane_; obstacles_ready = has_obstacles_; odom_ready = has_odometry_; start_released = start_gate_.released();}
    if (!lane_ready || (now - lane_time).seconds() > input_timeout_sec_) return PublishStop("lane missing or stale");
    if (!obstacles_ready || (now - obstacle_time).seconds() > obstacle_timeout_sec_) return PublishStop("obstacles missing or stale");
    if (!odom_ready || (now - odom_time).seconds() > odom_timeout_sec_) return PublishStop("odometry missing or stale");
    if (reverse_recovery_active_) {
      if (!enable_motion_ || !start_released) {
        reverse_recovery_active_ = false;
        return PublishStop("reverse recovery blocked by motion gate");
      }
      const float64 duration_sec = reverse_recovery_distance_m_ / reverse_recovery_speed_mps_;
      if ((now - reverse_recovery_start_time_).seconds() < duration_sec) {
        PublishReverseRecovery();
        return;
      }
      reverse_recovery_active_ = false;
      last_reverse_recovery_completion_time_ = now;
      return PublishStop("reverse recovery complete; replanning");
    }

    const ReferenceLaneSelection reference = SelectReferenceLane(
      snapshot.perceived_lanes, snapshot.obstacles, planning_parameters_);
    if (!reference.valid()) {
      all_collision_frame_count_ = 0;
      ++no_reference_frame_count_;
      if (no_reference_frame_count_ >= reverse_recovery_confirmation_frames_ &&
        BeginReverseRecovery(now, start_released))
      {
        return;
      }
      return PublishStop("no usable perceived lane");
    }
    no_reference_frame_count_ = 0;
    snapshot.reference_lane = SmoothReferenceLane(
      reference.lane, snapshot.perceived_lanes, snapshot.obstacles, planning_parameters_);
    const CornerPreview corner_preview = DetectCornerAhead(
      snapshot.reference_lane.path, corner_preview_distance_m_,
      corner_preview_min_heading_change_rad_);
    if (corner_preview.detected) {
      last_corner_preview_time_ = now;
    }
    const bool corner_hold_active = last_corner_preview_time_.nanoseconds() > 0 &&
      (now - last_corner_preview_time_).seconds() <= corner_preview_hold_sec_;
    if (corner_preview.detected || corner_hold_active) {
      snapshot.reference_lane.has_corner = true;
      snapshot.reference_lane.distance_to_corner_m =
        corner_preview.detected ? corner_preview.distance_m : 0.0;
    }
    PlanningParameters long_parameters = planning_parameters_;
    long_parameters.planning_horizon_m = planning_parameters_.long_preview_horizon_m;
    const PlanningResult long_preview_plan = PlanLocalPath(
      snapshot.reference_lane, snapshot.perceived_lanes, snapshot.obstacles, long_parameters);
    std::vector<float64> preview_collision_costs;
    preview_collision_costs.reserve(long_preview_plan.candidates.size());
    for (const auto & candidate : long_preview_plan.candidates) {
      preview_collision_costs.push_back(candidate.obstacle_collision_cost);
    }
    if (long_preview_plan.preferred_avoidance_direction != 0) {
      held_avoidance_direction_ = long_preview_plan.preferred_avoidance_direction;
      last_avoidance_direction_time_ = now;
    }
    const bool direction_hold_active = held_avoidance_direction_ != 0 &&
      last_avoidance_direction_time_.nanoseconds() > 0 &&
      (now - last_avoidance_direction_time_).seconds() <= avoidance_direction_hold_sec_;
    if (!direction_hold_active) held_avoidance_direction_ = 0;
    const PlanningResult plan = PlanLocalPathWithPreviewCosts(
      snapshot.reference_lane, snapshot.perceived_lanes, snapshot.obstacles, planning_parameters_,
      preview_collision_costs, held_avoidance_direction_);
    PublishPlanningDebug(snapshot.reference_lane, plan, &long_preview_plan);
    if (!plan.valid()) {
      const bool all_candidates_collide = !plan.candidates.empty() && std::all_of(
        plan.candidates.begin(), plan.candidates.end(),
        [](const CandidatePath & candidate) {return candidate.collision;});
      all_collision_frame_count_ = all_candidates_collide ? all_collision_frame_count_ + 1 : 0;
      if (all_candidates_collide &&
        all_collision_frame_count_ >= reverse_recovery_confirmation_frames_ &&
        BeginReverseRecovery(now, start_released))
      {
        return;
      }
      return PublishStop(std::string(PlanningStatusMessage(plan.status)));
    }
    all_collision_frame_count_ = 0;
    reverse_recovery_attempts_ = 0;
    snapshot.selected_lane = plan.selected_lane;
    {std::lock_guard<std::mutex> lock(state_mutex_); state_.selected_lane = snapshot.selected_lane;}
    // 출발 전에도 경로 생성과 RViz는 유지하고 실제 구동 명령만 차단한다.
    if (!start_released) return PublishStop("waiting for confirmed GREEN start signal");
    // 안전 모드에서도 경로 생성·충돌검사·RViz 시각화까지 수행하고 실제 구동 명령만 차단한다.
    if (!enable_motion_) return PublishStop("motion disabled (planning visualization active)");
    ControlCommand command = AdvancedStanleyControl(snapshot.selected_lane, snapshot.measured_speed_mps,
      previous_speed_command_mps_, previous_steering_angle_rad_, dt, control_parameters_);
    if (!command.valid()) return PublishStop(std::string(ControlStatusMessage(command.status)));
    float64 forward_speed_limit_mps = control_parameters_.maximum_speed_mps;
    // 1단 장기 프리뷰의 전방 방해 장애물이 감속 거리 안에 있으면 회피 전에 속도를 낮춘다.
    if (long_preview_plan.blocking_obstacle.valid &&
      long_preview_plan.blocking_obstacle.longitudinal_m <= obstacle_slow_distance_m_)
    {
      forward_speed_limit_mps = std::min(forward_speed_limit_mps, obstacle_slow_speed_mps_);
    }
    // 후진 직후에는 경로를 다시 안정적으로 잡을 때까지 전진 속도를 낮게 제한한다.
    const bool recovery_restart_active =
      last_reverse_recovery_completion_time_.nanoseconds() > 0 &&
      (now - last_reverse_recovery_completion_time_).seconds() <=
      reverse_recovery_restart_duration_sec_;
    if (recovery_restart_active) {
      forward_speed_limit_mps = std::min(
        forward_speed_limit_mps, reverse_recovery_restart_speed_mps_);
    }
    if (command.linear_velocity_mps > forward_speed_limit_mps) {
      command.linear_velocity_mps = forward_speed_limit_mps;
      command.angular_velocity_rps = ClampValue(
        BicycleYawRate(command.linear_velocity_mps, command.steering_angle_rad,
        control_parameters_.wheelbase_m),
        -control_parameters_.maximum_yaw_rate_rps,
        control_parameters_.maximum_yaw_rate_rps);
    }
    PublishMotionCommand(command);
    previous_speed_command_mps_ = command.linear_velocity_mps;
    previous_steering_angle_rad_ = command.steering_angle_rad;
    const std::string tracking_state = "tracking:" + std::string(LaneSourceName(reference.source));
    if (last_reported_state_ != tracking_state) {
      RCLCPP_INFO(get_logger(), "Tracking %s reference: offset=%.3fm safe=%zu/%zu",
        std::string(LaneSourceName(reference.source)).c_str(), plan.selected_lateral_offset_m,
        plan.collision_free_count, plan.candidate_count);
      last_reported_state_ = tracking_state;
    }
  }

  PlanningParameters planning_parameters_; ControlParameters control_parameters_;
  bool enable_motion_{false}; bool require_green_start_{true}; StartGate start_gate_; float64 input_timeout_sec_{0.5}; float64 obstacle_timeout_sec_{0.5}; float64 odom_timeout_sec_{0.5};
  float64 avoidance_direction_hold_sec_{0.80};
  float64 corner_preview_distance_m_{1.80};
  float64 corner_preview_min_heading_change_rad_{60.0 * c_PI / 180.0};
  float64 corner_preview_hold_sec_{0.90};
  float64 obstacle_slow_distance_m_{1.50};
  float64 obstacle_slow_speed_mps_{0.15};
  bool reverse_recovery_enabled_{true};
  int reverse_recovery_confirmation_frames_{4};
  float64 reverse_recovery_speed_mps_{0.05};
  float64 reverse_recovery_distance_m_{0.08};
  float64 reverse_recovery_steering_angle_rad_{-5.0 * c_PI / 180.0};
  int reverse_recovery_max_attempts_{1};
  float64 reverse_recovery_restart_speed_mps_{0.08};
  float64 reverse_recovery_restart_duration_sec_{1.0};
  bool publish_planning_debug_{true};
  rclcpp::Clock steady_clock_; std::mutex state_mutex_; SharedDrivingState state_;
  rclcpp::Time last_lane_time_{0, 0, RCL_STEADY_TIME}, last_obstacle_time_{0, 0, RCL_STEADY_TIME}, last_odom_time_{0, 0, RCL_STEADY_TIME}, last_control_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_avoidance_direction_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_corner_preview_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time reverse_recovery_start_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_reverse_recovery_completion_time_{0, 0, RCL_STEADY_TIME};
  int held_avoidance_direction_{0};
  int all_collision_frame_count_{0};
  int no_reference_frame_count_{0};
  int reverse_recovery_attempts_{0};
  bool reverse_recovery_active_{false};
  bool has_lane_{false}, has_obstacles_{false}, has_odometry_{false};
  float64 previous_speed_command_mps_{0.0}, previous_steering_angle_rad_{0.0};
  std::string last_reported_state_;
  rclcpp::Subscription<amet_msgs::msg::PlanningLaneResult>::SharedPtr lane_subscription_;
  rclcpp::Subscription<amet_msgs::msg::ObstacleArray>::SharedPtr obstacle_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_signal_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_; rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr planning_debug_publisher_;
};
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {rclcpp::spin(std::make_shared<ControlNode>());}
  catch (const std::exception & exception) {RCLCPP_FATAL(rclcpp::get_logger("amet_planning_control"), "%s", exception.what()); rclcpp::shutdown(); return 1;}
  rclcpp::shutdown(); return 0;
}
