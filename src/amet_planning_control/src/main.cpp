#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "Control/control.hpp"
#include "Global/global.hpp"
#include "Planning/planning.hpp"
#include "amet_msgs/msg/obstacle_array.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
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
    const auto obstacle_topic = declare_parameter<std::string>("obstacle_topic", "/obstacles");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odom");
    const auto vehicle_pose_topic = declare_parameter<std::string>(
      "vehicle_pose_topic", "/sim_truth_publisher/vehicle_pose");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/cmd_vel");
    const auto planning_debug_topic = declare_parameter<std::string>(
      "planning_debug_topic", "/amet/planning/debug_markers");
    publish_planning_debug_ = declare_parameter<bool>("publish_planning_debug", true);
    const float64 rate = declare_parameter<float64>("publish_rate_hz", 20.0);
    obstacle_timeout_sec_ = declare_parameter<float64>("obstacle_timeout_sec", 0.5);
    odom_timeout_sec_ = declare_parameter<float64>("odom_timeout_sec", 0.5);
    pose_timeout_sec_ = declare_parameter<float64>("pose_timeout_sec", 0.5);
    enable_motion_ = declare_parameter<bool>("enable_motion", false);
    global_frame_id_ = declare_parameter<std::string>("global_frame_id", "map");
    global_path_horizon_m_ = declare_parameter<float64>("global_path_horizon_m", 4.0);
    maximum_route_distance_m_ = declare_parameter<float64>("maximum_route_distance_m", 1.0);
    corner_curvature_threshold_per_m_ = declare_parameter<float64>(
      "corner_curvature_threshold_per_m", 1.0);
    corner_min_heading_change_rad_ = declare_parameter<float64>(
      "corner_min_heading_change_rad", 0.10);
    const auto route_file = declare_parameter<std::string>("route_file", "");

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
    local_planner_hold_sec_ = declare_parameter<float64>("local_planner.hold_sec", 0.50);

    control_parameters_.wheelbase_m = declare_parameter<float64>("wheelbase_m", 0.18);
    control_parameters_.control_point_offset_m = declare_parameter<float64>("control_point_offset_m", 0.0);
    control_parameters_.cruise_speed_mps = declare_parameter<float64>("cruise_speed_mps", 0.50);
    control_parameters_.corner_speed_mps = declare_parameter<float64>("corner_speed_mps", 0.25);
    control_parameters_.corner_slow_distance_m = declare_parameter<float64>("corner_slow_distance_m", 0.65);
    control_parameters_.lookahead_min_m = declare_parameter<float64>("lookahead_min_m", 0.12);
    control_parameters_.lookahead_max_m = declare_parameter<float64>("lookahead_max_m", 1.00);
    control_parameters_.lookahead_speed_gain_sec = declare_parameter<float64>("lookahead_speed_gain_sec", 1.0);
    control_parameters_.corner_lookahead_m = declare_parameter<float64>("corner_lookahead_m", 0.80);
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
    local_control_parameters_ = control_parameters_;
    local_control_parameters_.cruise_speed_mps = declare_parameter<float64>(
      "local_planner.speed_mps", 0.10);
    const float64 local_lookahead_m = declare_parameter<float64>(
      "local_planner.lookahead_m", 0.12);
    local_control_parameters_.lookahead_min_m = local_lookahead_m;
    local_control_parameters_.lookahead_max_m = local_lookahead_m;
    local_control_parameters_.lookahead_speed_gain_sec = 0.0;
    local_control_parameters_.corner_lookahead_m = local_lookahead_m;

    if (!IsFinite(rate) || rate <= 0.0 || obstacle_timeout_sec_ <= 0.0 ||
      odom_timeout_sec_ <= 0.0 ||
      pose_timeout_sec_ <= 0.0 || !IsFinite(local_planner_hold_sec_) || local_planner_hold_sec_ < 0.0)
    {
      throw std::invalid_argument("invalid rate or timeout");
    }
    ValidatePlanningParameters(planning_parameters_);
    ValidateControlParameters(control_parameters_);
    ValidateControlParameters(local_control_parameters_);
    if (!IsFinite(global_path_horizon_m_) ||
      global_path_horizon_m_ < planning_parameters_.planning_horizon_m ||
      global_path_horizon_m_ < control_parameters_.lookahead_max_m)
    {
      throw std::invalid_argument(
              "global_path_horizon_m must cover local planning and global lookahead");
    }
    if (planning_parameters_.planning_horizon_m <
      local_control_parameters_.lookahead_max_m)
    {
      throw std::invalid_argument(
              "local_planner.planning_horizon_m must cover local_planner.lookahead_m");
    }
    if (!IsFinite(maximum_route_distance_m_) || maximum_route_distance_m_ <= 0.0) {
      throw std::invalid_argument("maximum_route_distance_m must be positive");
    }
    if (!IsFinite(corner_curvature_threshold_per_m_) ||
      corner_curvature_threshold_per_m_ <= 0.0)
    {
      throw std::invalid_argument("corner_curvature_threshold_per_m must be positive");
    }
    if (!IsFinite(corner_min_heading_change_rad_) || corner_min_heading_change_rad_ < 0.0) {
      throw std::invalid_argument("corner_min_heading_change_rad must be non-negative");
    }
    map_route_ = LoadRouteWaypoints(route_file);

    publisher_ = create_publisher<geometry_msgs::msg::Twist>(output_topic, rclcpp::QoS(10).reliable());
    if (publish_planning_debug_) {
      planning_debug_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        planning_debug_topic, 10);
    }
    obstacle_subscription_ = create_subscription<amet_msgs::msg::ObstacleArray>(
      obstacle_topic, rclcpp::QoS(10).reliable(), std::bind(&ControlNode::OnObstacles, this, std::placeholders::_1));
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SensorDataQoS(), std::bind(&ControlNode::OnOdometry, this, std::placeholders::_1));
    vehicle_pose_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      vehicle_pose_topic, rclcpp::QoS(10).reliable(),
      std::bind(&ControlNode::OnVehiclePose, this, std::placeholders::_1));
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<float64>(1.0 / rate)), std::bind(&ControlNode::RunPlanningAndControl, this));
    last_control_time_ = steady_clock_.now();
    RCLCPP_WARN(
      get_logger(),
      "Integrated planning+Advanced Stanley %s; reference=global route; camera=unused; obstacles=%s output=%s",
      enable_motion_ ? "ENABLED" : "DISABLED", obstacle_topic.c_str(), output_topic.c_str());
    RCLCPP_INFO(
      get_logger(), "Loaded %zu global route points from %s; pose=%s frame=%s",
      map_route_.size(), route_file.c_str(), vehicle_pose_topic.c_str(), global_frame_id_.c_str());
  }

private:
  // 시뮬 map pose를 route.json 중심선의 전방 base_link 기준 경로로 변환한다.
  void OnVehiclePose(const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    const auto received_at = steady_clock_.now();
    VehiclePose2D pose;
    const auto & orientation = message->pose.orientation;
    const float64 quaternion_norm_squared =
      orientation.x * orientation.x + orientation.y * orientation.y +
      orientation.z * orientation.z + orientation.w * orientation.w;
    const bool frame_valid = message->header.frame_id == global_frame_id_;
    const bool quaternion_valid = IsFinite(quaternion_norm_squared) &&
      quaternion_norm_squared > 1.0e-12;

    if (frame_valid && quaternion_valid) {
      const float64 inverse_norm = 1.0 / std::sqrt(quaternion_norm_squared);
      const float64 qx = orientation.x * inverse_norm;
      const float64 qy = orientation.y * inverse_norm;
      const float64 qz = orientation.z * inverse_norm;
      const float64 qw = orientation.w * inverse_norm;
      pose.x = message->pose.position.x;
      pose.y = message->pose.position.y;
      pose.yaw_rad = std::atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz));
    }

    const GlobalPathResult global_path =
      frame_valid && quaternion_valid ?
      BuildVehicleFrameGlobalPath(map_route_, pose, global_path_horizon_m_) :
      GlobalPathResult{};

    std::lock_guard<std::mutex> lock(state_mutex_);
    last_pose_time_ = received_at;
    has_pose_ = true;
    global_path_valid_ = global_path.valid &&
      global_path.distance_to_route_m <= maximum_route_distance_m_;
    if (!global_path_valid_) {
      state_.reference_lane.valid = false;
      state_.reference_lane.path.clear();
      return;
    }

    state_.reference_lane.valid = true;
    state_.reference_lane.confidence = 1.0;
    state_.reference_lane.frame_sequence = ++global_frame_sequence_;
    state_.reference_lane.heading_rad = global_path.heading_rad;
    const PathCorner corner = DetectUpcomingCorner(
      global_path.path, corner_curvature_threshold_per_m_, corner_min_heading_change_rad_);
    state_.reference_lane.has_corner = corner.detected;
    state_.reference_lane.distance_to_corner_m = corner.detected ? corner.distance_m : 0.0;
    state_.reference_lane.drivable_grid = DrivableGrid{};
    state_.reference_lane.path = global_path.path;
    latest_route_segment_index_ = global_path.route_segment_index;
    latest_route_distance_m_ = global_path.distance_to_route_m;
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
    const ControlCommand * command)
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

    add_path(reference.path, "01_reference_global", 0, 0.0F, 0.65F, 1.0F, 0.018F, 0.02F);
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
    planning_debug_publisher_->publish(message);
  }

  // 한 타이머 주기에서 후보 경로 선택과 경로 추종을 메모리 내부 함수 호출로 연속 실행한다.
  void RunPlanningAndControl()
  {
    const auto now = steady_clock_.now();
    const float64 dt = ClampValue((now - last_control_time_).seconds(), 0.001, 0.10);
    last_control_time_ = now;
    SharedDrivingState snapshot;
    rclcpp::Time obstacle_time(0, 0, RCL_STEADY_TIME), odom_time(0, 0, RCL_STEADY_TIME);
    rclcpp::Time pose_time(0, 0, RCL_STEADY_TIME);
    bool obstacles_ready, odom_ready, pose_ready, global_path_valid;
    std::size_t route_segment_index;
    float64 route_distance_m;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      snapshot = state_;
      obstacle_time = last_obstacle_time_;
      odom_time = last_odom_time_;
      pose_time = last_pose_time_;
      obstacles_ready = has_obstacles_;
      odom_ready = has_odometry_;
      pose_ready = has_pose_;
      global_path_valid = global_path_valid_;
      route_segment_index = latest_route_segment_index_;
      route_distance_m = latest_route_distance_m_;
    }
    if (!obstacles_ready || (now - obstacle_time).seconds() > obstacle_timeout_sec_) return PublishStop("obstacles missing or stale");
    if (!odom_ready || (now - odom_time).seconds() > odom_timeout_sec_) return PublishStop("odometry missing or stale");
    if (!pose_ready || (now - pose_time).seconds() > pose_timeout_sec_)
    {
      return PublishStop("vehicle pose missing or stale");
    }
    if (!global_path_valid) {
      return PublishStop("global route projection invalid or too far");
    }

    const bool obstacle_on_preview_path = ShouldRunLocalPlanner(
      snapshot.reference_lane.path, snapshot.obstacles, planning_parameters_);
    if (obstacle_on_preview_path) last_local_planner_activation_time_ = now;
    const bool local_planner_active = obstacle_on_preview_path ||
      (last_local_planner_activation_time_.nanoseconds() > 0 &&
      (now - last_local_planner_activation_time_).seconds() <= local_planner_hold_sec_);
    PlanningResult plan;
    if (local_planner_active) {
      plan = PlanLocalPath(snapshot.reference_lane, snapshot.obstacles, planning_parameters_);
    } else {
      plan.status = PlanningStatus::kPlanned;
      plan.selected_lane = snapshot.reference_lane;
      plan.selected_lateral_offset_m = 0.0;
    }
    if (!plan.valid()) {
      PublishPlanningDebug(snapshot.reference_lane, plan, nullptr);
      return PublishStop(std::string(PlanningStatusMessage(plan.status)));
    }
    snapshot.selected_lane = plan.selected_lane;
    {std::lock_guard<std::mutex> lock(state_mutex_); state_.selected_lane = snapshot.selected_lane;}
    const ControlParameters & active_control_parameters =
      local_planner_active ? local_control_parameters_ : control_parameters_;
    const ControlCommand command = AdvancedStanleyControl(
      snapshot.selected_lane, snapshot.measured_speed_mps,
      previous_speed_command_mps_, previous_steering_angle_rad_, dt,
      active_control_parameters);
    PublishPlanningDebug(
      snapshot.reference_lane, plan, command.valid() ? &command : nullptr);
    if (!command.valid()) {
      return PublishStop(std::string(ControlStatusMessage(command.status)));
    }
    // 안전 모드에서도 실제 LD waypoint까지 계산·시각화하고 구동 명령만 차단한다.
    if (!enable_motion_) return PublishStop("motion disabled (planning visualization active)");
    PublishMotionCommand(command);
    previous_speed_command_mps_ = command.linear_velocity_mps;
    previous_steering_angle_rad_ = command.steering_angle_rad;
    const std::string tracking_state = local_planner_active ?
      "tracking local planner" : "tracking global route";
    if (last_reported_state_ != tracking_state) {
      if (local_planner_active) {
        RCLCPP_INFO(
          get_logger(),
          "LiDAR obstacle detected; local planner active: speed=%.3fm/s LD=%.3fm offset=%.3fm safe=%zu/%zu",
          local_control_parameters_.cruise_speed_mps,
          local_control_parameters_.lookahead_min_m,
          plan.selected_lateral_offset_m, plan.collision_free_count, plan.candidate_count);
      } else {
        RCLCPP_INFO(
          get_logger(),
          "Tracking global route directly: segment=%zu route_error=%.3fm speed=%.3fm/s LD=%.3fm",
          route_segment_index, route_distance_m, control_parameters_.cruise_speed_mps,
          command.lookahead_distance_m);
      }
      last_reported_state_ = tracking_state;
    }
  }

  PlanningParameters planning_parameters_;
  ControlParameters control_parameters_;
  ControlParameters local_control_parameters_;
  bool enable_motion_{false}; float64 obstacle_timeout_sec_{0.5}; float64 odom_timeout_sec_{0.5};
  float64 pose_timeout_sec_{0.5};
  float64 local_planner_hold_sec_{0.50};
  float64 global_path_horizon_m_{4.0};
  float64 maximum_route_distance_m_{1.0};
  float64 corner_curvature_threshold_per_m_{1.0};
  float64 corner_min_heading_change_rad_{0.10};
  std::string global_frame_id_{"map"};
  std::vector<Point2D> map_route_;
  bool publish_planning_debug_{true};
  rclcpp::Clock steady_clock_; std::mutex state_mutex_; SharedDrivingState state_;
  rclcpp::Time last_obstacle_time_{0, 0, RCL_STEADY_TIME}, last_odom_time_{0, 0, RCL_STEADY_TIME}, last_pose_time_{0, 0, RCL_STEADY_TIME}, last_control_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_local_planner_activation_time_{0, 0, RCL_STEADY_TIME};
  bool has_obstacles_{false}, has_odometry_{false}, has_pose_{false};
  bool global_path_valid_{false};
  std::size_t latest_route_segment_index_{0U};
  uint64 global_frame_sequence_{0U};
  float64 latest_route_distance_m_{0.0};
  float64 previous_speed_command_mps_{0.0}, previous_steering_angle_rad_{0.0};
  std::string last_reported_state_;
  rclcpp::Subscription<amet_msgs::msg::ObstacleArray>::SharedPtr obstacle_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr vehicle_pose_subscription_;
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
