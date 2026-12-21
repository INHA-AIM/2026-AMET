#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "Control/control.hpp"
#include "Control/speed_planner.hpp"
#include "Planning/avoidance_latch.hpp"
#include "Planning/corner_inside_blender.hpp"
#include "Planning/directional_recovery.hpp"
#include "Planning/feasible_path_memory.hpp"
#include "Planning/lane_pick.hpp"
#include "Planning/path_conditioner.hpp"
#include "Planning/path_memory.hpp"
#include "Planning/planning.hpp"
#include "amet_msgs/msg/obstacle_array.hpp"
#include "amet_msgs/msg/planning_lane_result.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

using namespace std;

class ControlNode final : public rclcpp::Node
{
public:
  ControlNode()
  : Node("amet_planning_control"), steady_clock_(RCL_STEADY_TIME)
  {
    const auto lane_topic = declare_parameter<std::string>("input_topic",
      "/amet/perception/planning_lane");
    const auto obstacle_topic = declare_parameter<std::string>("obstacle_topic", "/obstacles");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odom");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/cmd_vel");
    controller_mode_ = ParseControllerMode(
      declare_parameter<std::string>("controller_mode", "pure_pursuit"));
    const float64 rate = declare_parameter<float64>("publish_rate_hz", 20.0);
    input_timeout_sec_ = declare_parameter<float64>("input_timeout_sec", 0.5);
    obstacle_timeout_sec_ = declare_parameter<float64>("obstacle_timeout_sec", 0.5);
    odom_timeout_sec_ = declare_parameter<float64>("odom_timeout_sec", 0.5);
    enable_motion_ = declare_parameter<bool>("enable_motion", false);
    // 신호등을 몇 초 기다릴지. 이것 하나로 세 가지가 다 표현된다.
    //   -1  초록이 올 때까지 무한정 기다린다
    //    0  신호등을 보지 않고 즉시 출발 (신호등 없이 시험할 때)
    //   40  40 초 안에 초록이 오면 그때, 안 오면 40 초 뒤 출발 (기본 — 인식이
    //       실패해도 그 자리에 멈춰 있지 않고 출발한다)
    start_timeout_sec_ = declare_parameter<float64>("start_timeout_sec", 40.0);
    const auto start_signal_topic = declare_parameter<std::string>(
      "start_signal_topic", "/traffic_light/green_flag");
    start_gate_ = StartGate(start_timeout_sec_);
    // **테스트 전용, 대회 전 반드시 0으로 되돌릴 것.** 0(기본)이면 아무 영향 없다.
    // 0보다 크면 출발 신호가 열리는 즉시 차로 인지·장애물·주행 계획을 전부
    // 건너뛰고 이 속도로 직진만 한다 — 원태 신호등 노드가 실제로 GO를 넘겨
    // 바퀴까지 움직이는지만, 차로 인지 없이(트랙 없이) 확인하기 위한 손잡이다.
    test_creep_speed_mps_ = declare_parameter<float64>("test_creep_speed_mps", 0.0);
    if (!IsFinite(test_creep_speed_mps_) || test_creep_speed_mps_ < 0.0) {
      throw std::invalid_argument("test_creep_speed_mps must be non-negative");
    }
    // 경기 중 차로 인지가 잠깐 끊겨 0 속도로 멈추면, 운영진이 차로 안에 다시
    // 놓아도 카메라가 경로를 재획득하지 못한 채 계속 서 있을 수 있다.
    // 출발 뒤에는 인지·계획·센서 실패에도 마지막 조향각을 유지한 저속 명령으로
    // 재획득을 돕는다. 추종 이력이 없으면 초기값 0 rad로 저속 직진한다.
    // 0으로 두면 예전처럼 실패 즉시 정지한다.
    lane_loss_creep_speed_mps_ = declare_parameter<float64>(
      "lane_loss_creep_speed_mps", 0.10);
    if (!IsFinite(lane_loss_creep_speed_mps_) || lane_loss_creep_speed_mps_ < 0.0) {
      throw std::invalid_argument("lane_loss_creep_speed_mps must be non-negative");
    }
    // 장애물 회피를 끄면 라이다가 무엇을 주든 항상 중앙을 따른다. 회피가
    // 의심스러울 때 인지·추종만 따로 시험하기 위한 스위치다.
    enable_avoidance_ = declare_parameter<bool>("enable_avoidance", true);

    planning_parameters_.vehicle_half_length_m = declare_parameter<float64>(
      "vehicle_half_length_m", 0.135);
    planning_parameters_.vehicle_half_width_m = declare_parameter<float64>(
      "vehicle_half_width_m", 0.0975);
    planning_parameters_.road_edge_margin_m = declare_parameter<float64>(
      "road_edge_margin_m", 0.0);
    planning_parameters_.minimum_track_overlap_m = declare_parameter<float64>(
      "minimum_track_overlap_m", 0.01);
    planning_parameters_.obstacle_clearance_margin_m = declare_parameter<float64>(
      "obstacle_clearance_margin_m", 0.03);
    planning_parameters_.avoidance_activation_x_m = declare_parameter<float64>(
      "avoidance_activation_x_m", 1.40);
    const int avoidance_confirm_frames = declare_parameter<int>(
      "avoidance_confirm_frames", 2);
    const int pass_confirm_frames = declare_parameter<int>("pass_confirm_frames", 2);
    if (avoidance_confirm_frames < 1 || pass_confirm_frames < 1) {
      throw std::invalid_argument("avoidance confirmation counts must be positive");
    }
    planning_parameters_.avoidance_confirm_frames =
      static_cast<std::size_t>(avoidance_confirm_frames);
    planning_parameters_.pass_confirm_frames = static_cast<std::size_t>(pass_confirm_frames);
    planning_parameters_.obstacle_match_distance_m = declare_parameter<float64>(
      "obstacle_match_distance_m", 0.30);

    control_parameters_.wheelbase_m = declare_parameter<float64>("wheelbase_m", 0.18);
    control_parameters_.control_point_offset_m =
      declare_parameter<float64>("control_point_offset_m", 0.0);
    control_parameters_.cruise_speed_mps = declare_parameter<float64>("cruise_speed_mps", 0.10);
    control_parameters_.corner_speed_mps = declare_parameter<float64>("corner_speed_mps", 0.06);
    control_parameters_.minimum_speed_mps = declare_parameter<float64>("minimum_speed_mps", 0.0);
    control_parameters_.corner_slow_distance_m =
      declare_parameter<float64>("corner_slow_distance_m", 0.65);
    control_parameters_.lookahead_min_m = declare_parameter<float64>("lookahead_min_m", 0.12);
    control_parameters_.lookahead_max_m = declare_parameter<float64>("lookahead_max_m", 0.40);
    control_parameters_.lookahead_speed_gain_sec =
      declare_parameter<float64>("lookahead_speed_gain_sec", 1.0);
    control_parameters_.corner_lookahead_m = declare_parameter<float64>("corner_lookahead_m", 0.06);
    control_parameters_.pure_pursuit_lookahead_min_m = declare_parameter<float64>(
      "pure_pursuit_lookahead_min_m", 0.25);
    control_parameters_.pure_pursuit_lookahead_max_m = declare_parameter<float64>(
      "pure_pursuit_lookahead_max_m", 0.45);
    control_parameters_.pure_pursuit_lookahead_speed_gain_sec = declare_parameter<float64>(
      "pure_pursuit_lookahead_speed_gain_sec", 0.45);
    control_parameters_.minimum_confidence = declare_parameter<float64>("minimum_confidence", 0.50);
    control_parameters_.stanley_gain_low_speed =
      declare_parameter<float64>("stanley_gain_low_speed", 1.4);
    control_parameters_.stanley_gain_high_speed =
      declare_parameter<float64>("stanley_gain_high_speed", 0.1);
    control_parameters_.gain_speed_min_mps = declare_parameter<float64>("gain_speed_min_mps", 0.0);
    control_parameters_.gain_speed_max_mps = declare_parameter<float64>("gain_speed_max_mps", 1.0);
    control_parameters_.stanley_softening_mps = declare_parameter<float64>("stanley_softening_mps",
      0.3);
    control_parameters_.maximum_speed_mps = declare_parameter<float64>("maximum_speed_mps", 0.30);
    control_parameters_.maximum_steering_angle_rad =
      declare_parameter<float64>("maximum_steering_angle_rad", 0.3490658504);
    control_parameters_.maximum_steering_rate_rps =
      declare_parameter<float64>("maximum_steering_rate_rps", 10.471975512);
    control_parameters_.maximum_yaw_rate_rps = declare_parameter<float64>("maximum_yaw_rate_rps",
      2.50);
    control_parameters_.maximum_lateral_acceleration_mps2 =
      declare_parameter<float64>("maximum_lateral_acceleration_mps2", 2.50);
    control_parameters_.maximum_acceleration_mps2 =
      declare_parameter<float64>("maximum_acceleration_mps2", 0.25);
    control_parameters_.maximum_deceleration_mps2 =
      declare_parameter<float64>("maximum_deceleration_mps2", 0.50);
    control_parameters_.five_line_recovery_lookahead_m = declare_parameter<float64>(
      "five_line_recovery_lookahead_m", 0.30);
    control_parameters_.five_line_recovery_blend_ratio = declare_parameter<float64>(
      "five_line_recovery_blend_ratio", 0.30);

    curvature_speed_parameters_.enable = declare_parameter<bool>(
      "enable_curvature_speed_planner", true);
    curvature_speed_parameters_.preview_min_m = declare_parameter<float64>(
      "speed_preview_min_m", 0.20);
    curvature_speed_parameters_.preview_max_m = declare_parameter<float64>(
      "speed_preview_max_m", 1.20);
    curvature_speed_parameters_.corner_enter_curvature_m_inv = declare_parameter<float64>(
      "corner_enter_curvature_m_inv", 0.55);
    curvature_speed_parameters_.corner_exit_curvature_m_inv = declare_parameter<float64>(
      "corner_exit_curvature_m_inv", 0.35);
    const int speed_corner_enter_frames = declare_parameter<int>(
      "speed_corner_enter_confirm_frames", 2);
    const int speed_corner_exit_frames = declare_parameter<int>(
      "speed_corner_exit_confirm_frames", 3);
    if (speed_corner_enter_frames < 1 || speed_corner_exit_frames < 1) {
      throw std::invalid_argument("speed corner confirmation counts must be positive");
    }
    curvature_speed_parameters_.corner_enter_confirm_frames =
      static_cast<std::size_t>(speed_corner_enter_frames);
    curvature_speed_parameters_.corner_exit_confirm_frames =
      static_cast<std::size_t>(speed_corner_exit_frames);
    curvature_speed_parameters_.planned_lateral_acceleration_mps2 =
      declare_parameter<float64>("planned_lateral_acceleration_mps2", 0.80);
    curvature_speed_parameters_.approach_buffer_m = declare_parameter<float64>(
      "corner_approach_buffer_m", 0.10);

    path_conditioner_parameters_.enable = declare_parameter<bool>(
      "enable_path_conditioner", true);
    const int conditioned_path_point_count = declare_parameter<int>(
      "conditioned_path_point_count", 21);
    if (conditioned_path_point_count < 3) {
      throw std::invalid_argument("conditioned_path_point_count must be at least three");
    }
    path_conditioner_parameters_.output_point_count =
      static_cast<std::size_t>(conditioned_path_point_count);
    path_conditioner_parameters_.anchor_distance_m = declare_parameter<float64>(
      "path_anchor_distance_m", 0.20);
    const float64 steering_margin_deg = declare_parameter<float64>(
      "path_steering_margin_deg", 2.0);
    if (!IsFinite(steering_margin_deg) || steering_margin_deg < 0.0) {
      throw std::invalid_argument("path_steering_margin_deg must be finite and non-negative");
    }
    const float64 conditioned_steering_limit =
      control_parameters_.maximum_steering_angle_rad - steering_margin_deg * c_PI / 180.0;
    if (conditioned_steering_limit <= 0.0) {
      throw std::invalid_argument("path steering margin leaves no usable steering angle");
    }
    path_conditioner_parameters_.maximum_curvature_m_inv =
      std::tan(conditioned_steering_limit) / control_parameters_.wheelbase_m;

    corner_inside_parameters_.enable = declare_parameter<bool>(
      "enable_corner_inside_blend", true);
    corner_inside_parameters_.maximum_inside_ratio = declare_parameter<float64>(
      "corner_inside_ratio", 1.0);
    corner_inside_parameters_.curvature_threshold_m_inv = declare_parameter<float64>(
      "corner_inside_curvature_m_inv", 0.45);
    corner_inside_parameters_.transition_distance_m = declare_parameter<float64>(
      "corner_inside_transition_m", 0.25);

    path_memory_parameters_.enable = declare_parameter<bool>("enable_path_memory", true);
    path_memory_parameters_.retention_sec = declare_parameter<float64>(
      "path_memory_sec", 0.40);
    path_memory_parameters_.minimum_required_horizon_m = declare_parameter<float64>(
      "path_memory_minimum_horizon_m", 0.45);
    path_memory_parameters_.minimum_append_gap_m = declare_parameter<float64>(
      "path_memory_append_gap_m", 0.03);
    path_memory_parameters_.maximum_pose_jump_m = declare_parameter<float64>(
      "path_memory_max_pose_jump_m", 0.50);
    const float64 memory_max_yaw_jump_deg = declare_parameter<float64>(
      "path_memory_max_yaw_jump_deg", 45.0);
    path_memory_parameters_.maximum_yaw_jump_rad =
      memory_max_yaw_jump_deg * c_PI / 180.0;
    path_memory_parameters_.maximum_lateral_jump_m = declare_parameter<float64>(
      "path_memory_max_lateral_jump_m", 0.10);
    const float64 memory_max_heading_jump_deg = declare_parameter<float64>(
      "path_memory_max_heading_jump_deg", 20.0);
    path_memory_parameters_.maximum_heading_jump_rad =
      memory_max_heading_jump_deg * c_PI / 180.0;
    const int memory_jump_confirm_frames = declare_parameter<int>(
      "path_memory_jump_confirm_frames", 2);
    if (memory_jump_confirm_frames < 1) {
      throw std::invalid_argument("path memory jump confirmation must be positive");
    }
    path_memory_parameters_.jump_confirm_frames =
      static_cast<std::size_t>(memory_jump_confirm_frames);
    feasible_path_memory_parameters_.retention_sec = declare_parameter<float64>(
      "feasible_path_memory_sec", 0.40);
    feasible_path_memory_parameters_.maximum_pose_jump_m =
      path_memory_parameters_.maximum_pose_jump_m;
    feasible_path_memory_parameters_.maximum_yaw_jump_rad =
      path_memory_parameters_.maximum_yaw_jump_rad;

    if (!IsFinite(rate) || rate <= 0.0 || input_timeout_sec_ <= 0.0 ||
      obstacle_timeout_sec_ <= 0.0 || odom_timeout_sec_ <= 0.0)
    {
      throw std::invalid_argument("invalid rate or timeout");
    }
    ValidatePlanningParameters(planning_parameters_);
    ValidateControlParameters(control_parameters_);
    ValidateCurvatureSpeedPlannerParameters(curvature_speed_parameters_);
    ValidatePathConditionerParameters(path_conditioner_parameters_);
    ValidateCornerInsideBlendParameters(corner_inside_parameters_);
    ValidatePathMemoryParameters(path_memory_parameters_);
    ValidateFeasiblePathMemoryParameters(feasible_path_memory_parameters_);

    publisher_ = create_publisher<geometry_msgs::msg::Twist>(output_topic,
      rclcpp::QoS(10).reliable());
    lane_subscription_ = create_subscription<amet_msgs::msg::PlanningLaneResult>(
      lane_topic, rclcpp::QoS(1).reliable(),
      std::bind(&ControlNode::OnLane, this, std::placeholders::_1));
    obstacle_subscription_ = create_subscription<amet_msgs::msg::ObstacleArray>(
      obstacle_topic, rclcpp::QoS(10).reliable(),
      std::bind(&ControlNode::OnObstacles, this, std::placeholders::_1));
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SensorDataQoS(),
      std::bind(&ControlNode::OnOdometry, this, std::placeholders::_1));
    start_signal_subscription_ = create_subscription<std_msgs::msg::Bool>(
      start_signal_topic, rclcpp::QoS(1).reliable().transient_local(),
      std::bind(&ControlNode::OnStartSignal, this, std::placeholders::_1));
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<float64>(1.0 / rate)),
      std::bind(&ControlNode::RunPlanningAndControl, this));
    last_control_time_ = steady_clock_.now();
    RCLCPP_WARN(get_logger(),
      "Integrated planning+control %s; controller=%s lane=%s obstacles=%s output=%s "
      "start_gate=%s topic=%s",
      enable_motion_ ? "ENABLED" : "DISABLED", ControllerModeName(controller_mode_),
      lane_topic.c_str(), obstacle_topic.c_str(), output_topic.c_str(),
      start_timeout_sec_ < 0.0 ? "GREEN ONLY" :
      (start_timeout_sec_ == 0.0 ? "IMMEDIATE" : "GREEN OR TIMEOUT"),
      start_signal_topic.c_str());
  }

private:
  // 최신 인지 웨이포인트를 공용 주행 상태 구조체에 저장한다.
  void OnLane(const amet_msgs::msg::PlanningLaneResult::SharedPtr message)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    auto & perceived = state_.perceived_track;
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
        for (const auto & point : path) {target.path.push_back({point.x, point.y});}
      };

    // PlanningLaneResult의 legacy wire field 이름은 기존 bag 역직렬화를 위해
    // 유지하고, 이 ROS 경계에서 트랙 역할 이름으로 한 번만 변환한다.
    copy_path(perceived.track_center, message->valid, message->heading_rad, message->path);
    perceived.track_center.confidence = message->confidence;
    perceived.track_center.has_corner = message->has_corner;
    perceived.track_center.distance_to_corner_m = message->distance_to_corner_m;
    copy_path(perceived.left_track_boundary, message->white_left_valid,
      message->white_left_heading_rad, message->white_left_path);
    copy_path(perceived.left_lane_center, message->white_line1_valid,
      message->white_line1_heading_rad, message->white_line1_path);
    copy_path(perceived.right_lane_center, message->white_line2_valid,
      message->white_line2_heading_rad, message->white_line2_path);
    copy_path(perceived.right_track_boundary, message->white_right_valid,
      message->white_right_heading_rad, message->white_right_path);
    // 초기 5선 bag은 primary path가 비어 있고 white_center만 있을 수 있다.
    if (!IsUsableReferenceLane(perceived.track_center)) {
      copy_path(perceived.track_center, message->white_center_valid,
        message->white_center_heading_rad, message->white_center_path);
      perceived.track_center.confidence = message->confidence;
    }
    last_lane_time_ = steady_clock_.now(); has_lane_ = true;
  }

  // base_link 장애물 원 목록을 공용 주행 상태 구조체에 저장한다.
  void OnObstacles(const amet_msgs::msg::ObstacleArray::SharedPtr message)
  {
    if (!message->header.frame_id.empty() && message->header.frame_id != "base_link") {return;}
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.obstacles.clear();
    for (std::size_t i = 0; i < message->obstacles.size(); ++i) {
      const auto & o = message->obstacles[i];
      state_.obstacles.push_back({i, o.x, o.y, o.radius});
    }
    ++state_.obstacle_sequence;
    state_.obstacle_observation_time_sec =
      static_cast<float64>(message->header.stamp.sec) +
      1.0e-9 * static_cast<float64>(message->header.stamp.nanosec);
    if (state_.obstacle_observation_time_sec <= 0.0) {
      state_.obstacle_observation_time_sec = steady_clock_.now().seconds();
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
    state_.measured_yaw_rate_rps = message->twist.twist.angular.z;
    const auto & position = message->pose.pose.position;
    const auto & orientation = message->pose.pose.orientation;
    const float64 yaw = std::atan2(
      2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
      1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z));
    state_.odom_pose = OdomPose2D{
      IsFinite(position.x) && IsFinite(position.y) && IsFinite(yaw),
      position.x, position.y, yaw};
    last_odom_time_ = steady_clock_.now(); has_odometry_ = true;
  }

  // 출발 게이트 전 또는 enable_motion=false일 때만 0 속도 명령을 보낸다.
  void PublishStop(const std::string & reason, bool preserve_planner = false)
  {
    publisher_->publish(geometry_msgs::msg::Twist{});
    previous_speed_command_mps_ = 0.0; previous_steering_angle_rad_ = 0.0;
    if (!preserve_planner) {curvature_speed_planner_.Reset();}
    if (reason != last_reported_state_) {
      RCLCPP_WARN(get_logger(), "Publishing stop: %s", reason.c_str());
      last_reported_state_ = reason;
    }
  }

  // 대회에서는 트랙 위 정지가 복구 대상이 아니므로, 출발 게이트가 열린 뒤의
  // 일시적인 인지/계획/센서 실패는 0속도 대신 마지막 조향을 유지해 천천히
  // 진행한다. 한 번도 정상 추종하지 못했다면 저장 조향이 0이라 저속 직진한다.
  // Twist.angular.z 자체를 유지하면 속도가 바뀔 때 실제 조향각도 바뀌므로,
  // bicycle 식으로 복구 속도에 맞는 yaw rate를 다시 계산한다.
  void PublishLaneLossCreep(
    const std::string & reason, bool start_released,
    const ControlCommand & directional_recovery = ControlCommand{})
  {
    curvature_speed_planner_.Reset();
    if (!enable_motion_ || !start_released || lane_loss_creep_speed_mps_ <= 0.0)
    {
      return PublishStop(reason);
    }

    const bool uses_five_line = directional_recovery.valid();
    const float64 speed = uses_five_line ? directional_recovery.linear_velocity_mps :
      std::min(lane_loss_creep_speed_mps_, control_parameters_.maximum_speed_mps);
    const float64 steering = uses_five_line ? directional_recovery.steering_angle_rad :
      previous_steering_angle_rad_;
    geometry_msgs::msg::Twist message;
    message.linear.x = speed;
    message.angular.z = uses_five_line ? directional_recovery.angular_velocity_rps :
      ClampValue(
        BicycleYawRate(speed, steering, control_parameters_.wheelbase_m),
        -control_parameters_.maximum_yaw_rate_rps,
        control_parameters_.maximum_yaw_rate_rps);
    publisher_->publish(message);
    previous_speed_command_mps_ = speed;
    previous_steering_angle_rad_ = steering;

    const std::string recovery_state = std::string(
      uses_five_line ? "five-line blended creep: " : "lane-loss creep: ") + reason;
    if (recovery_state != last_reported_state_) {
      if (uses_five_line) {
        RCLCPP_WARN(get_logger(),
          "Five-line recovery creep at %.2f m/s, blended steering %.1f deg "
          "toward (%.2f, %.2f)m: %s",
          speed, steering * 180.0 / c_PI,
          directional_recovery.target_point.x, directional_recovery.target_point.y,
          reason.c_str());
      } else {
        RCLCPP_WARN(get_logger(),
          "Recovery creep at %.2f m/s while holding steering %.1f deg: %s",
          speed, steering * 180.0 / c_PI, reason.c_str());
      }
      last_reported_state_ = recovery_state;
    }
  }

  // 계산된 제어값을 공식 /cmd_vel Twist 메시지로 변환해 전송한다.
  void PublishMotionCommand(const ControlCommand & command)
  {
    geometry_msgs::msg::Twist message;
    message.linear.x = command.linear_velocity_mps;
    message.angular.z = command.angular_velocity_rps;
    publisher_->publish(message);
  }

  // 한 타이머 주기에서 후보 경로 선택과 경로 추종을 메모리 내부 함수 호출로 연속 실행한다.
  void RunPlanningAndControl()
  {
    const auto now = steady_clock_.now();
    const float64 dt = ClampValue((now - last_control_time_).seconds(), 0.001, 0.10);
    last_control_time_ = now;
    SharedDrivingState snapshot;
    rclcpp::Time lane_time(0, 0, RCL_STEADY_TIME), obstacle_time(0, 0, RCL_STEADY_TIME),
    odom_time(0, 0, RCL_STEADY_TIME);
    bool lane_ready, obstacles_ready, odom_ready, start_released, start_timed_out;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      snapshot = state_; lane_time = last_lane_time_; obstacle_time = last_obstacle_time_;
      odom_time = last_odom_time_; lane_ready = has_lane_; obstacles_ready = has_obstacles_;
      odom_ready = has_odometry_; start_released = start_gate_.released();
      start_timed_out = start_gate_.timed_out();
    }
    // **테스트 전용 손잡이.** test_creep_speed_mps 가 0보다 클 때만 들어온다
    // (기본 0, 이 블록은 평소 동작에 영향이 없다). 차로 인지가 아예 없어도
    // (lane_ready==false) 출발 신호만 열리면 저속 직진해, 신호등 노드가 실제로
    // GO 를 넘겨 바퀴를 움직이는지를 트랙 없이 확인한다. 대회 주행에서는
    // 반드시 0(또는 미지정)으로 둔다.
    if (enable_motion_ && start_released && test_creep_speed_mps_ > 0.0) {
      if (!test_creep_reported_) {
        test_creep_reported_ = true;
        RCLCPP_WARN(get_logger(),
          "TEST CREEP ACTIVE: start signal released, driving straight at %.2f m/s "
          "WITHOUT lane/obstacle checks (test_creep_speed_mps>0) — set it to 0 before the race",
          test_creep_speed_mps_);
      }
      geometry_msgs::msg::Twist command;
      command.linear.x = test_creep_speed_mps_;
      publisher_->publish(command);
      previous_speed_command_mps_ = test_creep_speed_mps_;
      return;
    }
    if (!lane_ready || (now - lane_time).seconds() > input_timeout_sec_) {
      return PublishLaneLossCreep(
        "lane topic missing or stale", start_released);
    }
    // 출발 시계는 **주행 준비가 된 뒤부터** 흐른다. 노드 시작부터 세면 인지
    // 모델이 로딩되는 몇 초가 그대로 카운트에 들어가, 5 초를 줘도 데이터가
    // 들어오자마자 열린다. 초록이 오면 시계와 무관하게 즉시 열린다.
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      start_gate_.Tick(dt);
      start_released = start_gate_.released();
      start_timed_out = start_gate_.timed_out();
    }
    // 회피를 껐으면 장애물이 없어도 달린다. 켰을 때만 신선도를 요구한다 —
    // 라이다가 죽은 채로 회피를 켜고 달리면 콘을 못 본 채 지나간다.
    if (enable_avoidance_ &&
      (!obstacles_ready || (now - obstacle_time).seconds() > obstacle_timeout_sec_))
    {
      return PublishLaneLossCreep("obstacles missing or stale", start_released);
    }
    if (!odom_ready || (now - odom_time).seconds() > odom_timeout_sec_) {
      return PublishLaneLossCreep("odometry missing or stale", start_released);
    }
    // 현재 프레임을 우선하고, 짧거나 빈 경로의 먼 꼬리만 odom으로 현재
    // base_link에 옮긴 과거 경로로 보완한다. 그 뒤 21점 곡률 제한 피팅을 하므로
    // 메모리점도 현재 관측과 동일한 물리·도로 envelope 검사를 거친다.
    PathMemoryReport memory_report;
    snapshot.perceived_track = path_memory_.Apply(
      snapshot.perceived_track, snapshot.odom_pose, now.seconds(),
      path_memory_parameters_, memory_report);
    if (memory_report.reset_for_pose_discontinuity) {
      curvature_speed_planner_.Reset();
      avoidance_latch_.Reset();
      feasible_path_memory_.Reset();
    }
    // 21점 conditioning 전에 성긴 다섯 경로를 보존한다. 아래 fallback은 이
    // 프레임의 path memory/temporal gate를 이미 통과한 경로만 사용한다.
    const PerceivedTrackGeometry sparse_recovery_track = snapshot.perceived_track;
    // 성긴 4~6점 후보를 차량 원점/현재 헤딩에서 시작하는 21점 곡률 제한
    // 경로로 먼저 바꾼다. 이 순서 덕분에 아래 장애물·도로 envelope 검사는
    // 원래 꺾인 선이 아니라 실제 제어기가 따라갈 경로를 검사한다.
    TrackConditionReport condition_report;
    snapshot.perceived_track = ConditionTrackPaths(
      snapshot.perceived_track, planning_parameters_, path_conditioner_parameters_,
      condition_report);

    // 다섯 경로 중 장애물을 비켜가면서 중앙에서 가장 가까운 것을 고른다.
    // 후보 격자를 다시 만들지 않는다 — 인지가 이미 한 곡선에서 다섯을 평행
    // 이동으로 내주므로, 그 위에 11 개 후보를 얹는 것은 같은 일을 두 번 하는
    // 것이다. 게다가 그 후보 격자는 실차에서 한 번도 회피한 적이 없다:
    // require_camera_confirmation 이 켜져 있어 /obstacles 가 전부 빈 배열이었다.
    TrackPathPickResult pick;
    AvoidanceDecision avoidance;
    AvoidancePhase avoidance_phase = AvoidancePhase::kIdle;
    std::string path_failure_reason;
    if (enable_avoidance_) {
      avoidance = avoidance_latch_.Update(
        snapshot.perceived_track, snapshot.obstacles, planning_parameters_,
        path_conditioner_parameters_, snapshot.obstacle_sequence,
        snapshot.obstacle_observation_time_sec,
        snapshot.measured_speed_mps,
        snapshot.measured_yaw_rate_rps, control_parameters_.wheelbase_m);
      pick = avoidance.pick;
      avoidance_phase = avoidance.phase;
      if (!avoidance.safe_to_drive) {
        path_failure_reason = avoidance.active ?
          "no swept-clear path on latched avoidance side" :
          "no usable perceived lane";
      }
    } else {
      avoidance_latch_.Reset();
      pick = PickTrackPath(
        snapshot.perceived_track, {}, planning_parameters_,
        path_conditioner_parameters_);
    }
    if (!pick.valid && path_failure_reason.empty()) {
      path_failure_reason = "no usable perceived lane";
    }

    bool recovered_feasible_path = false;
    FeasiblePathRecoveryReport feasible_report;
    if (!path_failure_reason.empty()) {
      std::vector<Obstacle2D> collision_obstacles;
      if (enable_avoidance_) {
        collision_obstacles = avoidance.active ?
          KeepNearbyLidarObstaclesForActiveAvoidance(snapshot.obstacles) :
          KeepObstaclesOnRoad(snapshot.obstacles, snapshot.perceived_track);
      }
      const TrackPathRole required_role = avoidance.active ?
        avoidance.held_role : TrackPathRole::kNone;
      PlanningLane recovered;
      if (!avoidance.active || required_role != TrackPathRole::kNone) {
        recovered = feasible_path_memory_.Recover(
          snapshot.odom_pose, now.seconds(),
          snapshot.perceived_track.left_track_boundary,
          snapshot.perceived_track.right_track_boundary,
          collision_obstacles, required_role, planning_parameters_,
          path_conditioner_parameters_, feasible_path_memory_parameters_, feasible_report);
      }
      if (feasible_report.valid) {
        pick.valid = true;
        pick.role = feasible_path_memory_.role();
        pick.lane = std::move(recovered);
        recovered_feasible_path = true;
      } else {
        const TrackPathRole recovery_role = avoidance.active ?
          avoidance.held_role : TrackPathRole::kTrackCenter;
        const ControlCommand directional_recovery = MakeSparseDirectionalRecovery(
          sparse_recovery_track, condition_report, recovery_role,
          collision_obstacles, previous_steering_angle_rad_, dt,
          lane_loss_creep_speed_mps_, planning_parameters_, control_parameters_);
        return PublishLaneLossCreep(
          path_failure_reason, start_released, directional_recovery);
      }
    }
    CornerInsideBlendReport corner_inside_report;
    if (!recovered_feasible_path) {
      const auto corner_collision_obstacles = enable_avoidance_ ?
        KeepObstaclesOnRoad(snapshot.obstacles, snapshot.perceived_track) :
        std::vector<Obstacle2D>{};
      pick.lane = BlendCornerInsidePath(
        snapshot.perceived_track, pick.lane, pick.role, avoidance.active,
        corner_collision_obstacles, planning_parameters_, path_conditioner_parameters_,
        corner_inside_parameters_, corner_inside_report);
    }
    snapshot.reference_lane = pick.lane;
    snapshot.selected_lane = pick.lane;
    if (!recovered_feasible_path) {
      feasible_path_memory_.Remember(
        snapshot.selected_lane, pick.role, snapshot.odom_pose, now.seconds());
    }
    {std::lock_guard<std::mutex> lock(state_mutex_); state_.selected_lane = snapshot.selected_lane;}
    const CurvatureSpeedPlan speed_plan = curvature_speed_planner_.Update(
      snapshot.selected_lane, snapshot.measured_speed_mps,
      control_parameters_, curvature_speed_parameters_);
    if (!speed_plan.valid) {
      return PublishLaneLossCreep(
        "invalid forward curvature speed plan", start_released);
    }
    // 출발 전에도 경로 생성과 RViz는 유지하고 실제 구동 명령만 차단한다.
    if (!start_released) {
      return PublishStop("waiting for start signal", true);
    }
    if (start_timed_out && !start_reported_) {
      start_reported_ = true;
      RCLCPP_WARN(get_logger(),
        "started on the %.1fs timeout without a GREEN latch", start_timeout_sec_);
    }
    // 안전 모드에서도 경로 생성·충돌검사·RViz 시각화까지 수행하고 실제 구동 명령만 차단한다.
    if (!enable_motion_) {
      return PublishStop("motion disabled (planning remains active)", true);
    }
    const ControlCommand command = TrackingControl(controller_mode_, snapshot.selected_lane,
      snapshot.measured_speed_mps,
      previous_speed_command_mps_, previous_steering_angle_rad_, dt, control_parameters_,
      speed_plan.enabled ? speed_plan.speed_limit_mps : -1.0);
    if (!command.valid()) {
      return PublishLaneLossCreep(
        std::string(ControlStatusMessage(command.status)), start_released);
    }
    PublishMotionCommand(command);
    previous_speed_command_mps_ = command.linear_velocity_mps;
    previous_steering_angle_rad_ = command.steering_angle_rad;
    const std::string tracking_state = "tracking:" + std::string(TrackPathRoleName(pick.role)) +
      ":avoidance-" + AvoidancePhaseName(avoidance_phase) +
      (avoidance.pass_tracking_active ? ":cone-pass-tracking" : "") +
      (memory_report.rejected_temporal_jump ? ":corridor-memory" : "") +
      (recovered_feasible_path ? ":path-memory" : "") +
      (corner_inside_report.applied ? ":corner-inside" : "") +
      ":controller-" + ControllerModeName(controller_mode_) +
      (speed_plan.corner_active ? ":corner" : ":straight");
    if (last_reported_state_ != tracking_state) {
      RCLCPP_INFO(get_logger(),
        "Tracking %s: clearance=%.3fm obstacles on road %zu/%zu avoidance=%s "
        "curve_p90=%.2f/m speed_limit=%.2fm/s",
        std::string(TrackPathRoleName(pick.role)).c_str(),
        pick.candidates.empty() ? 0.0 : pick.candidates.front().obstacle_clearance_m,
        pick.obstacles_on_road, pick.obstacles_seen, AvoidancePhaseName(avoidance_phase),
        speed_plan.robust_curvature_m_inv, speed_plan.speed_limit_mps);
      last_reported_state_ = tracking_state;
    }
  }

  PlanningParameters planning_parameters_; ControlParameters control_parameters_;
  CurvatureSpeedPlannerParameters curvature_speed_parameters_;
  PathConditionerParameters path_conditioner_parameters_;
  CornerInsideBlendParameters corner_inside_parameters_;
  PathMemoryParameters path_memory_parameters_;
  FeasiblePathMemoryParameters feasible_path_memory_parameters_;
  bool enable_motion_{false}; bool start_reported_{false}; float64 start_timeout_sec_{40.0};
  bool enable_avoidance_{true}; StartGate start_gate_; float64 input_timeout_sec_{0.5};
  float64 obstacle_timeout_sec_{0.5}; float64 odom_timeout_sec_{0.5};
  float64 test_creep_speed_mps_{0.0}; bool test_creep_reported_{false};
  float64 lane_loss_creep_speed_mps_{0.10};
  ObstacleAvoidanceLatch avoidance_latch_;
  CurvatureSpeedPlanner curvature_speed_planner_;
  TrackPathMemory path_memory_;
  FeasiblePathMemory feasible_path_memory_;
  ControllerMode controller_mode_{ControllerMode::kPurePursuit};
  rclcpp::Clock steady_clock_; std::mutex state_mutex_; SharedDrivingState state_;
  rclcpp::Time last_lane_time_{0, 0, RCL_STEADY_TIME}, last_obstacle_time_{0, 0, RCL_STEADY_TIME},
  last_odom_time_{0, 0, RCL_STEADY_TIME}, last_control_time_{0, 0, RCL_STEADY_TIME};
  bool has_lane_{false}, has_obstacles_{false}, has_odometry_{false};
  float64 previous_speed_command_mps_{0.0}, previous_steering_angle_rad_{0.0};
  std::string last_reported_state_;
  rclcpp::Subscription<amet_msgs::msg::PlanningLaneResult>::SharedPtr lane_subscription_;
  rclcpp::Subscription<amet_msgs::msg::ObstacleArray>::SharedPtr obstacle_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_signal_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ControlNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("amet_planning_control"), "%s", exception.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}
