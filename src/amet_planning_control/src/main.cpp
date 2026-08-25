#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "Control/control.hpp"
#include "Global/global.hpp"
#include "Planning/planning.hpp"
#include "amet_msgs/msg/obstacle_array.hpp"
#include "amet_msgs/msg/planning_lane_result.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std;

class ControlNode final : public rclcpp::Node
{
public:
  ControlNode() : Node("amet_planning_control"), steady_clock_(RCL_STEADY_TIME)
  {
    const auto lane_topic = declare_parameter<std::string>(
      "input_topic", "/amet/perception/planning_lane");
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
    driving_mode_preview_distance_m_ = declare_parameter<float64>(
      "driving_mode_selection.preview_distance_m", 2.0);
    const float64 s_curve_min_angle_deg = declare_parameter<float64>(
      "driving_mode_selection.s_curve_min_angle_deg", 10.0);
    const float64 corner_min_angle_deg = declare_parameter<float64>(
      "driving_mode_selection.corner_min_angle_deg", 85.0);
    s_curve_min_heading_change_rad_ = s_curve_min_angle_deg * c_PI / 180.0;
    corner_min_heading_change_rad_ = corner_min_angle_deg * c_PI / 180.0;

    const int candidate_count = declare_parameter<int>("local_planner.candidate_path_count", 11);
    if (candidate_count < 1) throw std::invalid_argument("candidate_path_count must be positive");
    planning_parameters_.candidate_path_count = static_cast<std::size_t>(candidate_count);
    planning_parameters_.lateral_sample_spacing_m = declare_parameter<float64>(
      "local_planner.lateral_sample_spacing_m", 0.06);
    planning_parameters_.planning_horizon_m = declare_parameter<float64>(
      "local_planner.planning_horizon_m", 1.20);
    planning_parameters_.path_sample_spacing_m = declare_parameter<float64>(
      "local_planner.path_sample_spacing_m", 0.04);
    planning_parameters_.center_offset_weight = declare_parameter<float64>(
      "local_planner.center_offset_weight", 1.0);
    planning_parameters_.smoothness_weight = declare_parameter<float64>(
      "local_planner.smoothness_weight", 0.15);
    planning_parameters_.drivable_area_weight = declare_parameter<float64>(
      "local_planner.drivable_area_weight", 0.0);
    planning_parameters_.obstacle_collision_weight = declare_parameter<float64>(
      "local_planner.obstacle_collision_weight", 100.0);
    planning_parameters_.obstacle_preview_horizon_m = declare_parameter<float64>(
      "local_planner.obstacle_preview_horizon_m", 1.50);
    planning_parameters_.corner_candidate_horizon_m = declare_parameter<float64>(
      "local_planner.corner_candidate_horizon_m", 1.80);
    const float64 corner_candidate_min_angle_deg = declare_parameter<float64>(
      "local_planner.corner_candidate_min_angle_deg", 60.0);
    corner_candidate_min_heading_change_rad_ = corner_candidate_min_angle_deg * c_PI / 180.0;
    corner_preview_hold_sec_ = declare_parameter<float64>(
      "local_planner.corner_preview_hold_sec", 0.70);
    const int preview_cost_spread_candidates = declare_parameter<int>(
      "local_planner.preview_cost_spread_candidates", 2);
    if (preview_cost_spread_candidates < 0) {
      throw std::invalid_argument("preview_cost_spread_candidates must be non-negative");
    }
    planning_parameters_.preview_cost_spread_candidates =
      static_cast<std::size_t>(preview_cost_spread_candidates);
    planning_parameters_.preview_cost_spread_decay = declare_parameter<float64>(
      "local_planner.preview_cost_spread_decay", 0.65);
    local_planner_hold_sec_ = declare_parameter<float64>("local_planner.hold_sec", 0.50);
    path_switch_cost_margin_ = declare_parameter<float64>(
      "local_planner.path_switch_cost_margin", 2.0);
    path_switch_confirmation_frames_ = declare_parameter<int>(
      "local_planner.path_switch_confirmation_frames", 3);

    control_parameters_.wheelbase_m = declare_parameter<float64>("wheelbase_m", 0.18);
    control_parameters_.control_point_offset_m = declare_parameter<float64>("control_point_offset_m", 0.0);
    control_parameters_.minimum_confidence = declare_parameter<float64>("minimum_confidence", 0.50);
    control_parameters_.stanley_gain_low_speed = declare_parameter<float64>("stanley_gain_low_speed", 1.4);
    control_parameters_.stanley_gain_high_speed = declare_parameter<float64>("stanley_gain_high_speed", 0.1);
    control_parameters_.gain_speed_min_mps = declare_parameter<float64>("gain_speed_min_mps", 0.0);
    control_parameters_.gain_speed_max_mps = declare_parameter<float64>("gain_speed_max_mps", 1.0);
    control_parameters_.stanley_softening_mps = declare_parameter<float64>("stanley_softening_mps", 0.3);
    control_parameters_.maximum_speed_mps = declare_parameter<float64>("maximum_speed_mps", 0.50);
    control_parameters_.maximum_steering_angle_rad = declare_parameter<float64>("maximum_steering_angle_rad", 0.3490658504);
    control_parameters_.maximum_steering_rate_rps = declare_parameter<float64>("maximum_steering_rate_rps", 10.471975512);
    control_parameters_.maximum_yaw_rate_rps = declare_parameter<float64>("maximum_yaw_rate_rps", 0.80);
    control_parameters_.maximum_lateral_acceleration_mps2 = declare_parameter<float64>("maximum_lateral_acceleration_mps2", 0.40);
    control_parameters_.maximum_acceleration_mps2 = declare_parameter<float64>("maximum_acceleration_mps2", 0.25);
    control_parameters_.maximum_deceleration_mps2 = declare_parameter<float64>("maximum_deceleration_mps2", 0.50);

    auto configure_mode = [this](
      ControlParameters & target, const std::string & name,
      float64 default_speed_mps, float64 default_lookahead_m)
      {
        target = control_parameters_;
        target.cruise_speed_mps = declare_parameter<float64>(
          "driving_modes." + name + ".speed_mps", default_speed_mps);
        const float64 lookahead_m = declare_parameter<float64>(
          "driving_modes." + name + ".lookahead_m", default_lookahead_m);
        // 모드가 speed와 LD를 전부 결정하므로 기존 코너 보정은 중립화한다.
        target.corner_speed_mps = target.cruise_speed_mps;
        target.corner_slow_distance_m = 0.0;
        target.lookahead_min_m = lookahead_m;
        target.lookahead_max_m = lookahead_m;
        target.lookahead_speed_gain_sec = 0.0;
        target.corner_lookahead_m = lookahead_m;
      };
    configure_mode(straight_control_parameters_, "straight", 1.00, 1.30);
    configure_mode(s_curve_control_parameters_, "s_curve", 0.50, 1.10);
    configure_mode(corner_control_parameters_, "corner", 0.30, 1.00);
    configure_mode(obstacle_control_parameters_, "obstacle", 0.30, 0.20);
    configure_mode(right_corner_control_parameters_, "r_corner", 0.50, 1.10);

    if (!IsFinite(rate) || rate <= 0.0 || input_timeout_sec_ <= 0.0 ||
      obstacle_timeout_sec_ <= 0.0 || odom_timeout_sec_ <= 0.0 ||
      !IsFinite(local_planner_hold_sec_) || local_planner_hold_sec_ < 0.0 ||
      !IsFinite(corner_preview_hold_sec_) || corner_preview_hold_sec_ < 0.0 ||
      !IsFinite(path_switch_cost_margin_) || path_switch_cost_margin_ < 0.0 ||
      path_switch_confirmation_frames_ < 1)
    {
      throw std::invalid_argument("invalid rate or timeout");
    }
    ValidatePlanningParameters(planning_parameters_);
    ValidateControlParameters(straight_control_parameters_);
    ValidateControlParameters(s_curve_control_parameters_);
    ValidateControlParameters(corner_control_parameters_);
    ValidateControlParameters(obstacle_control_parameters_);
    ValidateControlParameters(right_corner_control_parameters_);
    if (planning_parameters_.planning_horizon_m <
      obstacle_control_parameters_.lookahead_max_m)
    {
      throw std::invalid_argument(
              "local_planner.planning_horizon_m must cover driving_modes.obstacle.lookahead_m");
    }
    if (!IsFinite(driving_mode_preview_distance_m_) || driving_mode_preview_distance_m_ <= 0.0 ||
      !IsFinite(s_curve_min_heading_change_rad_) || s_curve_min_heading_change_rad_ < 0.0 ||
      !IsFinite(corner_min_heading_change_rad_) ||
      corner_min_heading_change_rad_ <= s_curve_min_heading_change_rad_ ||
      corner_min_heading_change_rad_ > c_PI ||
      !IsFinite(corner_candidate_min_heading_change_rad_) ||
      corner_candidate_min_heading_change_rad_ <= 0.0 ||
      corner_candidate_min_heading_change_rad_ > c_PI)
    {
      throw std::invalid_argument("invalid driving mode angle thresholds or preview distance");
    }
    publisher_ = create_publisher<geometry_msgs::msg::Twist>(output_topic, rclcpp::QoS(10).reliable());
    if (publish_planning_debug_) {
      planning_debug_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        planning_debug_topic, 10);
    }
    lane_subscription_ = create_subscription<amet_msgs::msg::PlanningLaneResult>(
      lane_topic, rclcpp::QoS(1).reliable(),
      std::bind(&ControlNode::OnLane, this, std::placeholders::_1));
    obstacle_subscription_ = create_subscription<amet_msgs::msg::ObstacleArray>(
      obstacle_topic, rclcpp::QoS(10).reliable(), std::bind(&ControlNode::OnObstacles, this, std::placeholders::_1));
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SensorDataQoS(), std::bind(&ControlNode::OnOdometry, this, std::placeholders::_1));
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<float64>(1.0 / rate)), std::bind(&ControlNode::RunPlanningAndControl, this));
    last_control_time_ = steady_clock_.now();
    RCLCPP_WARN(
      get_logger(),
      "Integrated planning+Advanced Stanley %s; reference=perception white_center %s; obstacles=%s output=%s",
      enable_motion_ ? "ENABLED" : "DISABLED", lane_topic.c_str(),
      obstacle_topic.c_str(), output_topic.c_str());
  }

private:
  // 주행가능영역에서 생성한 base_link white_center 경로를 판제 기준경로로 저장한다.
  void OnLane(const amet_msgs::msg::PlanningLaneResult::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.reference_lane.valid =
      message->white_center_valid && message->white_center_path.size() >= 2U;
    state_.reference_lane.confidence = state_.reference_lane.valid ? 1.0 : 0.0;
    state_.reference_lane.frame_sequence = message->frame_sequence;
    state_.reference_lane.heading_rad = message->white_center_heading_rad;
    state_.reference_lane.drivable_grid.resolution_m = message->drivable_resolution_m;
    state_.reference_lane.drivable_grid.x_min_m = message->drivable_x_min_m;
    state_.reference_lane.drivable_grid.y_min_m = message->drivable_y_min_m;
    state_.reference_lane.drivable_grid.width = message->drivable_width;
    state_.reference_lane.drivable_grid.height = message->drivable_height;
    state_.reference_lane.drivable_grid.data.assign(
      message->drivable_data.begin(), message->drivable_data.end());
    state_.reference_lane.path.clear();
    state_.reference_lane.path.reserve(message->white_center_path.size());
    for (const auto & point : message->white_center_path) {
      state_.reference_lane.path.push_back(Point2D{point.x, point.y});
    }
    state_.perception_left_boundary.clear();
    if (message->white_left_valid) {
      state_.perception_left_boundary.reserve(message->white_left_path.size());
      for (const auto & point : message->white_left_path) {
        state_.perception_left_boundary.push_back(Point2D{point.x, point.y});
      }
    }
    state_.perception_right_boundary.clear();
    if (message->white_right_valid) {
      state_.perception_right_boundary.reserve(message->white_right_path.size());
      for (const auto & point : message->white_right_path) {
        state_.perception_right_boundary.push_back(Point2D{point.x, point.y});
      }
    }
    const DrivingModeSelection route_mode = SelectDrivingMode(
      state_.reference_lane.path, false, driving_mode_preview_distance_m_,
      s_curve_min_heading_change_rad_, corner_min_heading_change_rad_);
    state_.reference_lane.has_corner =
      route_mode.mode == DrivingMode::kCorner ||
      route_mode.mode == DrivingMode::kRightCorner;
    state_.reference_lane.distance_to_corner_m = message->distance_to_corner_m;
    last_lane_time_ = steady_clock_.now();
    has_lane_ = true;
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

  // 기준·후보·선택 경로와 실제 LD waypoint를 base_link 디버그 마커로 발행한다.
  void PublishPlanningDebug(
    const PlanningLane & reference, const PlanningResult & plan,
    const vector<Point2D> & left_boundary, const vector<Point2D> & right_boundary,
    const PlanningResult * long_preview, const ControlCommand * command,
    DrivingMode driving_mode)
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

    add_path(left_boundary, "00_road_edge_left", 0,
      0.15F, 0.47F, 1.0F, 0.014F, 0.01F);
    add_path(right_boundary, "00_road_edge_right", 0,
      0.0F, 0.85F, 0.2F, 0.014F, 0.01F);
    add_path(reference.path, "01_reference_perception", 0,
      1.0F, 1.0F, 0.0F, 0.018F, 0.02F);
    if (long_preview != nullptr) {
      for (size_t index = 0; index < long_preview->candidates.size(); ++index) {
        add_path(long_preview->candidates[index].path, "02_long_preview_orange",
          static_cast<int>(index), 1.0F, 0.55F, 0.0F, 0.010F, 0.025F);
      }
    }
    for (size_t index = 0; index < plan.candidates.size(); ++index) {
      const auto & candidate = plan.candidates[index];
      if (candidate.collision) {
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
    if (command != nullptr && command->valid() &&
      IsFinite(command->target_point.x) && IsFinite(command->target_point.y))
    {
      visualization_msgs::msg::Marker target;
      target.header.frame_id = "base_link";
      target.header.stamp = clear.header.stamp;
      target.ns = "05_lookahead_target";
      target.id = 0;
      target.type = visualization_msgs::msg::Marker::POINTS;
      target.action = visualization_msgs::msg::Marker::ADD;
      target.pose.orientation.w = 1.0;
      target.scale.x = 0.07;
      target.scale.y = 0.07;
      target.color.r = 1.0F;
      target.color.g = 0.0F;
      target.color.b = 1.0F;
      target.color.a = 1.0F;
      geometry_msgs::msg::Point waypoint;
      waypoint.x = command->target_point.x;
      waypoint.y = command->target_point.y;
      waypoint.z = 0.08;
      target.points.push_back(waypoint);
      message.markers.push_back(target);
    }
    visualization_msgs::msg::Marker mode;
    mode.header.frame_id = "base_link";
    mode.header.stamp = clear.header.stamp;
    mode.ns = "06_driving_mode";
    mode.id = 0;
    mode.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    mode.action = visualization_msgs::msg::Marker::ADD;
    mode.pose.orientation.w = 1.0;
    mode.pose.position.x = 0.20;
    mode.pose.position.z = 0.20;
    mode.scale.z = 0.08;
    mode.color.r = 1.0F;
    mode.color.g = 1.0F;
    mode.color.b = 1.0F;
    mode.color.a = 1.0F;
    mode.text = "MODE[" + std::to_string(static_cast<unsigned int>(driving_mode)) + "] " +
      std::string(DrivingModeName(driving_mode));
    message.markers.push_back(mode);
    planning_debug_publisher_->publish(message);
  }

  const ControlParameters & ControlParametersForMode(DrivingMode mode) const noexcept
  {
    switch (mode) {
      case DrivingMode::kStraight:
        return straight_control_parameters_;
      case DrivingMode::kSCurve:
        return s_curve_control_parameters_;
      case DrivingMode::kCorner:
        return corner_control_parameters_;
      case DrivingMode::kObstacle:
        return obstacle_control_parameters_;
      case DrivingMode::kRightCorner:
        return right_corner_control_parameters_;
    }
    return straight_control_parameters_;
  }

  void ResetPathSelectionHysteresis()
  {
    has_previous_selected_offset_ = false;
    previous_selected_offset_m_ = 0.0;
    pending_selected_offset_m_ = 0.0;
    pending_switch_frames_ = 0;
  }

  void StabilizeSelectedPath(PlanningResult & plan)
  {
    if (!plan.valid() || plan.candidates.empty()) return;
    const auto closest_candidate = [&plan](float64 offset) -> const CandidatePath * {
        const CandidatePath * closest = nullptr;
        float64 closest_distance = std::numeric_limits<float64>::infinity();
        for (const auto & candidate : plan.candidates) {
          const float64 distance = std::abs(candidate.lateral_offset_m - offset);
          if (distance < closest_distance) {
            closest = &candidate;
            closest_distance = distance;
          }
        }
        return closest;
      };
    const CandidatePath * proposed = closest_candidate(plan.selected_lateral_offset_m);
    if (proposed == nullptr) return;
    if (!has_previous_selected_offset_) {
      previous_selected_offset_m_ = proposed->lateral_offset_m;
      has_previous_selected_offset_ = true;
      return;
    }
    const CandidatePath * current = closest_candidate(previous_selected_offset_m_);
    if (current == nullptr) {
      previous_selected_offset_m_ = proposed->lateral_offset_m;
      pending_switch_frames_ = 0;
      return;
    }
    const float64 same_candidate_tolerance =
      planning_parameters_.lateral_sample_spacing_m * 0.5;
    if (std::abs(proposed->lateral_offset_m - current->lateral_offset_m) <=
      same_candidate_tolerance)
    {
      previous_selected_offset_m_ = proposed->lateral_offset_m;
      pending_switch_frames_ = 0;
      return;
    }

    const bool worthwhile = IsCandidateSwitchWorthwhile(
      current->cost, proposed->cost, path_switch_cost_margin_);
    if (worthwhile) {
      if (std::abs(pending_selected_offset_m_ - proposed->lateral_offset_m) <=
        same_candidate_tolerance)
      {
        ++pending_switch_frames_;
      } else {
        pending_selected_offset_m_ = proposed->lateral_offset_m;
        pending_switch_frames_ = 1;
      }
    } else {
      pending_switch_frames_ = 0;
    }

    if (worthwhile && pending_switch_frames_ >= path_switch_confirmation_frames_) {
      previous_selected_offset_m_ = proposed->lateral_offset_m;
      pending_switch_frames_ = 0;
      return;
    }
    plan.selected_lateral_offset_m = current->lateral_offset_m;
    plan.selected_lane.path = current->path;
    plan.selected_lane.valid = true;
  }

  // 한 타이머 주기에서 후보 경로 선택과 경로 추종을 메모리 내부 함수 호출로 연속 실행한다.
  void RunPlanningAndControl()
  {
    const auto now = steady_clock_.now();
    const float64 dt = ClampValue((now - last_control_time_).seconds(), 0.001, 0.10);
    last_control_time_ = now;
    SharedDrivingState snapshot;
    rclcpp::Time lane_time(0, 0, RCL_STEADY_TIME);
    rclcpp::Time obstacle_time(0, 0, RCL_STEADY_TIME);
    rclcpp::Time odom_time(0, 0, RCL_STEADY_TIME);
    bool lane_ready, obstacles_ready, odom_ready;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      snapshot = state_;
      lane_time = last_lane_time_;
      obstacle_time = last_obstacle_time_;
      odom_time = last_odom_time_;
      lane_ready = has_lane_;
      obstacles_ready = has_obstacles_;
      odom_ready = has_odometry_;
    }
    if (!lane_ready || (now - lane_time).seconds() > input_timeout_sec_) {
      return PublishStop("perception lane missing or stale");
    }
    if (!obstacles_ready || (now - obstacle_time).seconds() > obstacle_timeout_sec_) return PublishStop("obstacles missing or stale");
    if (!odom_ready || (now - odom_time).seconds() > odom_timeout_sec_) return PublishStop("odometry missing or stale");
    if (!snapshot.reference_lane.valid || snapshot.reference_lane.path.size() < 2U) {
      return PublishStop("perception lane invalid");
    }

    const DrivingModeSelection geometric_mode = SelectDrivingMode(
      snapshot.reference_lane.path, false,
      driving_mode_preview_distance_m_, s_curve_min_heading_change_rad_,
      corner_min_heading_change_rad_);
    const bool corner_preview_detected =
      geometric_mode.maximum_heading_change_rad >= corner_candidate_min_heading_change_rad_;
    if (corner_preview_detected) {
      last_corner_preview_activation_time_ = now;
    }
    const bool extended_corner_preview = corner_preview_detected ||
      (last_corner_preview_activation_time_.nanoseconds() > 0 &&
      (now - last_corner_preview_activation_time_).seconds() <= corner_preview_hold_sec_);
    PlanningResult long_preview_plan;
    std::vector<float64> preview_collision_costs;
    bool obstacle_on_long_candidate = false;
    if (extended_corner_preview) {
      PlanningParameters long_parameters = planning_parameters_;
      long_parameters.planning_horizon_m = planning_parameters_.corner_candidate_horizon_m;
      long_preview_plan = PlanLocalPath(
        snapshot.reference_lane, snapshot.obstacles, long_parameters);
      preview_collision_costs.reserve(long_preview_plan.candidates.size());
      for (const auto & candidate : long_preview_plan.candidates) {
        preview_collision_costs.push_back(candidate.obstacle_collision_cost);
        obstacle_on_long_candidate = obstacle_on_long_candidate || candidate.collision;
      }
    }
    const bool obstacle_on_preview_path = ShouldRunLocalPlanner(
      snapshot.reference_lane.path, snapshot.obstacles, planning_parameters_);
    if (obstacle_on_preview_path || obstacle_on_long_candidate) {
      last_local_planner_activation_time_ = now;
    }
    const bool local_planner_active = obstacle_on_preview_path || obstacle_on_long_candidate ||
      (last_local_planner_activation_time_.nanoseconds() > 0 &&
      (now - last_local_planner_activation_time_).seconds() <= local_planner_hold_sec_);
    const DrivingModeSelection driving_mode = SelectDrivingMode(
      snapshot.reference_lane.path, local_planner_active,
      driving_mode_preview_distance_m_, s_curve_min_heading_change_rad_,
      corner_min_heading_change_rad_);
    PlanningResult plan;
    if (local_planner_active) {
      plan = PlanLocalPathWithPreviewCosts(
        snapshot.reference_lane, snapshot.obstacles, planning_parameters_,
        preview_collision_costs);
      StabilizeSelectedPath(plan);
    } else {
      ResetPathSelectionHysteresis();
      plan.status = PlanningStatus::kPlanned;
      plan.selected_lane = snapshot.reference_lane;
      plan.selected_lateral_offset_m = 0.0;
    }
    if (!plan.valid()) {
      PublishPlanningDebug(
        snapshot.reference_lane, plan,
        snapshot.perception_left_boundary, snapshot.perception_right_boundary,
        extended_corner_preview ? &long_preview_plan : nullptr,
        nullptr, driving_mode.mode);
      return PublishStop(std::string(PlanningStatusMessage(plan.status)));
    }
    snapshot.selected_lane = plan.selected_lane;
    {std::lock_guard<std::mutex> lock(state_mutex_); state_.selected_lane = snapshot.selected_lane;}
    const ControlParameters & active_control_parameters =
      ControlParametersForMode(driving_mode.mode);
    const ControlCommand command = AdvancedStanleyControl(
      snapshot.selected_lane, snapshot.measured_speed_mps,
      previous_speed_command_mps_, previous_steering_angle_rad_, dt,
      active_control_parameters);
    PublishPlanningDebug(
      snapshot.reference_lane, plan,
      snapshot.perception_left_boundary, snapshot.perception_right_boundary,
      extended_corner_preview ? &long_preview_plan : nullptr,
      command.valid() ? &command : nullptr,
      driving_mode.mode);
    if (!command.valid()) {
      return PublishStop(std::string(ControlStatusMessage(command.status)));
    }
    // 안전 모드에서도 실제 LD waypoint까지 계산·시각화하고 구동 명령만 차단한다.
    if (!enable_motion_) return PublishStop("motion disabled (planning visualization active)");
    PublishMotionCommand(command);
    previous_speed_command_mps_ = command.linear_velocity_mps;
    previous_steering_angle_rad_ = command.steering_angle_rad;
    const std::string tracking_state =
      "tracking mode " + std::string(DrivingModeName(driving_mode.mode));
    if (last_reported_state_ != tracking_state) {
      RCLCPP_INFO(
        get_logger(),
        "Driving mode[%u]=%s: heading_change=%.1fdeg signed_heading_change=%.1fdeg speed_setting=%.3fm/s speed_command=%.3fm/s LD=%.3fm frame=%lu offset=%.3fm safe=%zu/%zu",
        static_cast<unsigned int>(driving_mode.mode),
        std::string(DrivingModeName(driving_mode.mode)).c_str(),
        driving_mode.maximum_heading_change_rad * 180.0 / c_PI,
        driving_mode.signed_maximum_heading_change_rad * 180.0 / c_PI,
        active_control_parameters.cruise_speed_mps,
        command.linear_velocity_mps, command.lookahead_distance_m,
        static_cast<unsigned long>(snapshot.reference_lane.frame_sequence),
        plan.selected_lateral_offset_m, plan.collision_free_count, plan.candidate_count);
      last_reported_state_ = tracking_state;
    }
  }

  PlanningParameters planning_parameters_;
  ControlParameters control_parameters_;
  ControlParameters straight_control_parameters_;
  ControlParameters s_curve_control_parameters_;
  ControlParameters corner_control_parameters_;
  ControlParameters obstacle_control_parameters_;
  ControlParameters right_corner_control_parameters_;
  bool enable_motion_{false}; float64 input_timeout_sec_{0.5};
  float64 obstacle_timeout_sec_{0.5}; float64 odom_timeout_sec_{0.5};
  float64 local_planner_hold_sec_{0.50};
  float64 corner_preview_hold_sec_{0.70};
  float64 path_switch_cost_margin_{2.0};
  int path_switch_confirmation_frames_{3};
  float64 driving_mode_preview_distance_m_{2.0};
  float64 s_curve_min_heading_change_rad_{10.0 * c_PI / 180.0};
  float64 corner_min_heading_change_rad_{85.0 * c_PI / 180.0};
  float64 corner_candidate_min_heading_change_rad_{60.0 * c_PI / 180.0};
  bool publish_planning_debug_{true};
  rclcpp::Clock steady_clock_; std::mutex state_mutex_; SharedDrivingState state_;
  rclcpp::Time last_lane_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_obstacle_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_odom_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_control_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_local_planner_activation_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_corner_preview_activation_time_{0, 0, RCL_STEADY_TIME};
  bool has_lane_{false}, has_obstacles_{false}, has_odometry_{false};
  float64 previous_speed_command_mps_{0.0}, previous_steering_angle_rad_{0.0};
  bool has_previous_selected_offset_{false};
  float64 previous_selected_offset_m_{0.0};
  float64 pending_selected_offset_m_{0.0};
  int pending_switch_frames_{0};
  std::string last_reported_state_;
  rclcpp::Subscription<amet_msgs::msg::PlanningLaneResult>::SharedPtr lane_subscription_;
  rclcpp::Subscription<amet_msgs::msg::ObstacleArray>::SharedPtr obstacle_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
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
