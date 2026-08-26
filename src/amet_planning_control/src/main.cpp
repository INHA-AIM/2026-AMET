#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "Control/control.hpp"
#include "Planning/corridor_guard.hpp"
#include "Planning/lane_pick.hpp"
#include "Planning/planning.hpp"
#include "amet_msgs/msg/obstacle_array.hpp"
#include "amet_msgs/msg/planning_lane_result.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include <sstream>

#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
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
    // 신호등을 몇 초 기다릴지. 이것 하나로 세 가지가 다 표현된다.
    //   -1  초록이 올 때까지 무한정 기다린다 (기본 — 대회에서 빨간불에
    //       자동 출발하는 사고를 막는다)
    //    0  신호등을 보지 않고 즉시 출발 (신호등 없이 시험할 때)
    //    5  5 초 안에 초록이 오면 그때, 안 오면 5 초 뒤 출발
    // 인식이 실패해도 주행 시험을 계속하고 싶으면 이 값을 **명시적으로** 유한하게 준다.
    start_timeout_sec_ = declare_parameter<float64>("start_timeout_sec", -1.0);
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
    // 장애물 회피를 끄면 라이다가 무엇을 주든 항상 중앙을 따른다. 회피가
    // 의심스러울 때 인지·추종만 따로 시험하기 위한 스위치다.
    enable_avoidance_ = declare_parameter<bool>("enable_avoidance", true);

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
    //: 다섯 경로 선택의 시험용 손잡이. 셋 다 0 이면 이전 동작으로 돌아간다.
    planning_parameters_.corner_inside_deg = declare_parameter<float64>("corner_inside_deg", 20.0);
    planning_parameters_.lane_hold_scale = declare_parameter<float64>("lane_hold_scale", 1.0);
    planning_parameters_.avoid_margin_m = declare_parameter<float64>("avoid_margin_m", 0.06);
    //: A. 코리도가 시사하는 곡률이 이보다 급하면 인지 오류로 보고 버린다.
    //: 0 이면 검사를 끈다. 기본은 차의 최대 곡률(최소 회전반경 0.4945 m).
    corridor_guard_parameters_.max_curvature =
      declare_parameter<float64>("corridor_max_curvature", 2.022);
    //: B. 버린 자리를 직전 코리도로 몇 초까지 메울지. 0 이면 한 프레임만.
    corridor_guard_parameters_.memory_sec =
      declare_parameter<float64>("corridor_memory_sec", 0.5);
    //: 동적 속도 조절기. false 면 예전 규칙(조향 곡률 + corner flag)만 쓴다.
    governor_parameters_.enable = declare_parameter<bool>("enable_speed_governor", true);
    governor_parameters_.preview_time_sec =
      declare_parameter<float64>("speed_preview_time_sec", 2.0);
    governor_parameters_.nominal_road_half_width_m =
      declare_parameter<float64>("speed_nominal_road_half_width_m", 0.36);
    governor_parameters_.minimum_road_half_width_m =
      declare_parameter<float64>("speed_minimum_road_half_width_m", 0.22);
    governor_parameters_.obstacle_slow_distance_m =
      declare_parameter<float64>("speed_obstacle_slow_distance_m", 0.80);
    governor_parameters_.blend_softness_mps =
      declare_parameter<float64>("speed_blend_softness_mps", 0.10);
    avoidance_direction_hold_sec_ = declare_parameter<float64>("avoidance_direction_hold_sec", 0.80);

    control_parameters_.wheelbase_m = declare_parameter<float64>("wheelbase_m", 0.18);
    control_parameters_.control_point_offset_m = declare_parameter<float64>("control_point_offset_m", 0.0);
    control_parameters_.cruise_speed_mps = declare_parameter<float64>("cruise_speed_mps", 0.10);
    control_parameters_.corner_speed_mps = declare_parameter<float64>("corner_speed_mps", 0.06);
    control_parameters_.minimum_speed_mps = declare_parameter<float64>("minimum_speed_mps", 0.0);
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
    //: 이번 주행이 무슨 설정이었는지. run.sh 가 환경변수 요약을 넣어 준다.
    run_label_ = declare_parameter<std::string>("run_label", "");

    if (!IsFinite(rate) || rate <= 0.0 || input_timeout_sec_ <= 0.0 ||
      obstacle_timeout_sec_ <= 0.0 || odom_timeout_sec_ <= 0.0 || !IsFinite(avoidance_direction_hold_sec_) || avoidance_direction_hold_sec_ < 0.0) throw std::invalid_argument("invalid rate, timeout, or avoidance direction hold");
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
    // 이번 주행의 설정을 bag 에 남긴다. 녹화를 띄워 둔 채 옵션만 바꿔 여러 번
    // 달릴 것이므로, bag 하나 안에서 어느 구간이 어떤 설정이었는지 구분할
    // 방법이 없으면 나중에 무엇이 좋았는지 고를 수가 없다. transient_local 로
    // 늦게 붙는 녹화도 받게 하고, 그래도 놓치는 경우가 있어 2 초마다 다시 낸다.
    run_config_publisher_ = create_publisher<std_msgs::msg::String>(
      "/amet/run_config", rclcpp::QoS(1).reliable().transient_local());
    run_config_message_.data = DescribeRunConfiguration();
    run_config_publisher_->publish(run_config_message_);
    run_config_timer_ = create_wall_timer(std::chrono::seconds(2),
      [this]() {run_config_publisher_->publish(run_config_message_);});
    RCLCPP_WARN(get_logger(), "run_config: %s", run_config_message_.data.c_str());

    // 지금까지 "Publishing stop: ..."/"Tracking ..."/속도 조절기 내역이 /rosout
    // 로만 나가는데, 녹화 스크립트가 /rosout 을 기본 제외한다 — bag 만으로는
    // 언제 왜 멈췄는지, 어느 순간 무엇이 속도를 눌렀는지 재구성할 수 없었다
    // (2026-08-26 세션 분석 때 이 구멍 때문에 원인을 못 좁혔다). 매 주기
    // publish 하는 순수 진단 토픽으로 뺀다 — 판단 로직은 손대지 않는다.
    diag_publisher_ = create_publisher<std_msgs::msg::String>(
      "/amet/planning_diag", rclcpp::QoS(10));

    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<float64>(1.0 / rate)), std::bind(&ControlNode::RunPlanningAndControl, this));
    last_control_time_ = steady_clock_.now();
    RCLCPP_WARN(get_logger(),
      "Integrated planning+Advanced Stanley %s; lane=%s obstacles=%s output=%s start_gate=%s topic=%s",
      enable_motion_ ? "ENABLED" : "DISABLED", lane_topic.c_str(), obstacle_topic.c_str(),
      output_topic.c_str(),
      start_timeout_sec_ < 0.0 ? "GREEN ONLY" :
      (start_timeout_sec_ == 0.0 ? "IMMEDIATE" : "GREEN OR TIMEOUT"),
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
    state_.measured_yaw_rate_rps = message->twist.twist.angular.z;
    last_odom_time_ = steady_clock_.now(); has_odometry_ = true;
  }

  // 안전 조건이 깨졌을 때 영속 상태를 초기화하고 0 속도 명령을 보낸다.
  void PublishStop(const std::string & reason, const CorridorGuardReport * guard = nullptr)
  {
    publisher_->publish(geometry_msgs::msg::Twist{});
    previous_speed_command_mps_ = 0.0; previous_steering_angle_rad_ = 0.0;
    lane_pick_memory_ = LanePickMemory{};
    corridor_guard_.Reset();
    if (reason != last_reported_state_) {RCLCPP_WARN(get_logger(), "Publishing stop: %s", reason.c_str()); last_reported_state_ = reason;}
    PublishDiag(reason, nullptr, guard, nullptr);
  }

  // /rosout 없이도 bag 만으로 "언제 왜 멈췄는지 / 무엇을 추종 중이었는지 /
  // 조절기의 어느 항이 속도를 눌렀는지"를 재구성할 수 있게 매 주기 낸다.
  void PublishDiag(
    const std::string & state, const LanePickResult * pick,
    const CorridorGuardReport * guard, const SpeedGovernorReport * governor)
  {
    std::ostringstream out;
    out.setf(std::ios::fixed); out.precision(3);
    out << "{\"state\":\"" << state << "\"";
    if (pick != nullptr) {
      out << ",\"source\":\"" << std::string(LaneSourceName(pick->source)) << "\""
          << ",\"holding\":" << (pick->holding ? "true" : "false")
          << ",\"obstacles_on_road\":" << pick->obstacles_on_road
          << ",\"corner_deg\":" << pick->corner_deg;
    }
    if (guard != nullptr) {
      out << ",\"corridor_curvature\":" << guard->curvature
          << ",\"corridor_infeasible\":" << (guard->infeasible ? "true" : "false")
          << ",\"corridor_from_memory\":" << (guard->filled_from_memory ? "true" : "false");
    }
    if (governor != nullptr) {
      out << ",\"speed_curvature_limit\":" << governor->curvature_limit_mps
          << ",\"speed_visibility_limit\":" << governor->visibility_limit_mps
          << ",\"speed_width_limit\":" << governor->width_limit_mps
          << ",\"speed_obstacle_limit\":" << governor->obstacle_limit_mps
          << ",\"speed_blended\":" << governor->blended_mps;
    }
    out << "}";
    std_msgs::msg::String message;
    message.data = out.str();
    diag_publisher_->publish(message);
  }

  // 계산된 제어값을 공식 /cmd_vel Twist 메시지로 변환해 전송한다.
  void PublishMotionCommand(const ControlCommand & command)
  {
    geometry_msgs::msg::Twist message;
    message.linear.x = command.linear_velocity_mps;
    message.angular.z = command.angular_velocity_rps;
    publisher_->publish(message);
  }

  // 기준·후보·폐기·선택 경로를 base_link 버드아이뷰용 RViz 마커로 발행한다.
  void PublishPlanningDebug(const PlanningLane & reference, const PlanningResult & plan)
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
      PublishDiag("test creep (no lane/obstacle checks)", nullptr, nullptr, nullptr);
      return;
    }
    if (!lane_ready || (now - lane_time).seconds() > input_timeout_sec_) return PublishStop("lane missing or stale");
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
      return PublishStop("obstacles missing or stale");
    }
    if (!odom_ready || (now - odom_time).seconds() > odom_timeout_sec_) return PublishStop("odometry missing or stale");

    // 다섯 경로 중 장애물을 비켜가면서 중앙에서 가장 가까운 것을 고른다.
    // 후보 격자를 다시 만들지 않는다 — 인지가 이미 한 곡선에서 다섯을 평행
    // 이동으로 내주므로, 그 위에 11 개 후보를 얹는 것은 같은 일을 두 번 하는
    // 것이다. 게다가 그 후보 격자는 실차에서 한 번도 회피한 적이 없다:
    // require_camera_confirmation 이 켜져 있어 /obstacles 가 전부 빈 배열이었다.
    // 인지가 낸 코리도를 먼저 거른다. 실현 불가능한 곡률은 급한 코너가 아니라
    // 인지 오류이고(08-26 bag 에서 전체의 7.8%), 그대로 넘기면 조향이 포화한
    // 채로 덜컥거린다.
    const CorridorGuardReport guard = corridor_guard_.Apply(
      snapshot.perceived_lanes, snapshot.measured_speed_mps, snapshot.measured_yaw_rate_rps,
      dt, corridor_guard_parameters_);
    if (guard.infeasible && !guard_reported_) {
      guard_reported_ = true;
      RCLCPP_WARN(get_logger(),
        "corridor implied curvature %.2f 1/m exceeds %.2f; holding the last one",
        guard.curvature, corridor_guard_parameters_.max_curvature);
    }
    const LanePickResult pick = PickLane(
      snapshot.perceived_lanes,
      enable_avoidance_ ? snapshot.obstacles : std::vector<Obstacle2D>{},
      planning_parameters_, &lane_pick_memory_, dt, snapshot.measured_speed_mps);
    if (!pick.valid) return PublishStop("no usable perceived lane", &guard);
    snapshot.reference_lane = pick.lane;
    snapshot.selected_lane = pick.lane;
    {std::lock_guard<std::mutex> lock(state_mutex_); state_.selected_lane = snapshot.selected_lane;}
    // 출발 전에도 경로 생성과 RViz는 유지하고 실제 구동 명령만 차단한다.
    if (!start_released) {
      return PublishStop("waiting for start signal");
    }
    if (start_timed_out && !start_reported_) {
      start_reported_ = true;
      RCLCPP_WARN(get_logger(),
        "started on the %.1fs timeout without a GREEN latch", start_timeout_sec_);
    }
    // 안전 모드에서도 경로 생성·충돌검사·RViz 시각화까지 수행하고 실제 구동 명령만 차단한다.
    if (!enable_motion_) return PublishStop("motion disabled (planning visualization active)");
    SpeedGovernorInput situation;
    situation.corridor_curvature = ImpliedCurvature(snapshot.selected_lane.path);
    if (!snapshot.selected_lane.path.empty()) {
      situation.corridor_reach_m = snapshot.selected_lane.path.back().x;
    }
    // 도로폭은 좌우 경계 경로의 간격에서 온다. 한쪽만 보이면 모르는 것으로
    // 두고 폭 제한을 걸지 않는다.
    situation.road_half_width_m = RoadHalfWidth(snapshot.perceived_lanes);
    if (pick.obstacles_on_road > 0U) {
      float64 nearest = std::numeric_limits<float64>::infinity();
      for (const auto & obstacle : snapshot.obstacles) {
        if (obstacle.x > 0.0) nearest = std::min(nearest, obstacle.x);
      }
      if (std::isfinite(nearest)) situation.obstacle_distance_m = nearest;
    }
    SpeedGovernorReport governor_report;
    const ControlCommand command = AdvancedStanleyControl(snapshot.selected_lane, snapshot.measured_speed_mps,
      previous_speed_command_mps_, previous_steering_angle_rad_, dt, control_parameters_,
      &governor_parameters_, &situation, &governor_report);
    if (!command.valid()) return PublishStop(std::string(ControlStatusMessage(command.status)));
    PublishMotionCommand(command);
    previous_speed_command_mps_ = command.linear_velocity_mps;
    previous_steering_angle_rad_ = command.steering_angle_rad;
    const std::string tracking_state = "tracking:" + std::string(LaneSourceName(pick.source));
    if (last_reported_state_ != tracking_state) {
      RCLCPP_INFO(get_logger(),
        "Tracking %s: clearance=%.3fm obstacles on road %zu/%zu",
        std::string(LaneSourceName(pick.source)).c_str(),
        pick.candidates.empty() ? 0.0 : pick.candidates.front().obstacle_clearance_m,
        pick.obstacles_on_road, pick.obstacles_seen);
      last_reported_state_ = tracking_state;
    }
    PublishDiag("driving", &pick, &guard, &governor_report);
  }

  PlanningParameters planning_parameters_; ControlParameters control_parameters_;
  bool enable_motion_{false}; bool start_reported_{false}; float64 start_timeout_sec_{-1.0}; bool enable_avoidance_{true}; StartGate start_gate_; float64 input_timeout_sec_{0.5}; float64 obstacle_timeout_sec_{0.5}; float64 odom_timeout_sec_{0.5};
  float64 test_creep_speed_mps_{0.0}; bool test_creep_reported_{false};
  float64 avoidance_direction_hold_sec_{0.80};
  bool publish_planning_debug_{true};
  rclcpp::Clock steady_clock_; std::mutex state_mutex_; SharedDrivingState state_;
  rclcpp::Time last_lane_time_{0, 0, RCL_STEADY_TIME}, last_obstacle_time_{0, 0, RCL_STEADY_TIME}, last_odom_time_{0, 0, RCL_STEADY_TIME}, last_control_time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time last_avoidance_direction_time_{0, 0, RCL_STEADY_TIME};
  int held_avoidance_direction_{0};
  bool has_lane_{false}, has_obstacles_{false}, has_odometry_{false};
  float64 previous_speed_command_mps_{0.0}, previous_steering_angle_rad_{0.0};
  // 사람이 읽고 grep 할 수 있는 한 줄. bag 에서 이 토픽만 뽑으면 구간별 설정이
  // 그대로 나온다.
  [[nodiscard]] std::string DescribeRunConfiguration() const
  {
    std::ostringstream out;
    out.setf(std::ios::fixed);
    out.precision(3);
    out << "label=" << (run_label_.empty() ? "(none)" : run_label_)
        << " motion=" << (enable_motion_ ? "on" : "off")
        << " avoidance=" << (enable_avoidance_ ? "on" : "off")
        << " start_timeout=" << start_timeout_sec_
        << " cruise=" << control_parameters_.cruise_speed_mps
        << " min=" << control_parameters_.minimum_speed_mps
        << " max=" << control_parameters_.maximum_speed_mps
        << " accel=" << control_parameters_.maximum_acceleration_mps2
        << " decel=" << control_parameters_.maximum_deceleration_mps2
        << " a_lat=" << control_parameters_.maximum_lateral_acceleration_mps2
        << " steer_max=" << control_parameters_.maximum_steering_angle_rad
        << " steer_rate=" << control_parameters_.maximum_steering_rate_rps
        << " corner_inside_deg=" << planning_parameters_.corner_inside_deg
        << " lane_hold_scale=" << planning_parameters_.lane_hold_scale
        << " avoid_margin_m=" << planning_parameters_.avoid_margin_m
        << " corridor_max_k=" << corridor_guard_parameters_.max_curvature
        << " corridor_memory_sec=" << corridor_guard_parameters_.memory_sec
        << " governor=" << (governor_parameters_.enable ? "on" : "off")
        << " preview_sec=" << governor_parameters_.preview_time_sec
        << " obstacle_slow_m=" << governor_parameters_.obstacle_slow_distance_m
        << " blend_mps=" << governor_parameters_.blend_softness_mps;
    return out.str();
  }

  std::string run_label_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr run_config_publisher_;
  std_msgs::msg::String run_config_message_;
  rclcpp::TimerBase::SharedPtr run_config_timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diag_publisher_;
  LanePickMemory lane_pick_memory_{};
  CorridorGuard corridor_guard_{};
  CorridorGuardParameters corridor_guard_parameters_{};
  SpeedGovernorParameters governor_parameters_{};
  bool guard_reported_{false};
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
