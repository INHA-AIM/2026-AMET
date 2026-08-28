#ifndef AMET_PLANNING_CONTROL__GLOBAL__GLOBAL_HPP_
#define AMET_PLANNING_CONTROL__GLOBAL__GLOBAL_HPP_

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

using uint64 = std::uint64_t;
using float64 = double;

inline constexpr float64 c_PI = 3.14159265358979323846;
inline constexpr float64 c_MIN_SEGMENT_LENGTH_SQUARED = 1.0e-10;
inline constexpr float64 c_MIN_CURVATURE = 1.0e-9;

// ==================== 기본 좌표·인지 구조체 ====================
struct Point2D
{
  float64 x{0.0};
  float64 y{0.0};
};

struct Obstacle2D
{
  std::size_t id{0};
  float64 x{0.0};
  float64 y{0.0};
  float64 radius{0.0};
};

struct OdomPose2D
{
  bool valid{false};
  float64 x{0.0};
  float64 y{0.0};
  float64 yaw_rad{0.0};
};

// 카메라가 base_link 좌표계로 제공하는 주행가능영역 격자 데이터.
struct DrivableGrid
{
  float64 resolution_m{0.0};
  float64 x_min_m{0.0};
  float64 y_min_m{0.0};
  std::size_t width{0};
  std::size_t height{0};
  std::vector<std::int8_t> data;
};

struct PlanningLane
{
  bool valid{false};
  uint64 frame_sequence{0};
  float64 confidence{0.0};
  std::vector<Point2D> path;
  float64 heading_rad{0.0};
  bool has_corner{false};
  float64 distance_to_corner_m{0.0};
  DrivableGrid drivable_grid;
};

// 주행 경로의 의미를 색/과거 구현명(line1, line2)이 아니라 트랙에서의 역할로
// 표현한다. ROS 메시지의 기존 필드는 오래된 bag 호환을 위해 main.cpp 경계에서만
// 변환한다.
enum class TrackPathRole
{
  kNone,
  kTrackCenter,
  kLeftLaneCenter,
  kRightLaneCenter,
  kLeftTrackBoundary,
  kRightTrackBoundary,
  kLeftEmergencyLimit,
  kRightEmergencyLimit
};

struct PerceivedTrackGeometry
{
  PlanningLane left_track_boundary;
  PlanningLane left_lane_center;
  PlanningLane track_center;
  PlanningLane right_lane_center;
  PlanningLane right_track_boundary;
  DrivableGrid drivable_grid;
};

struct ReferenceLaneSelection
{
  TrackPathRole role{TrackPathRole::kNone};
  PlanningLane lane;
  [[nodiscard]] bool valid() const noexcept {return role != TrackPathRole::kNone && lane.valid;}
};

struct SharedDrivingState
{
  PerceivedTrackGeometry perceived_track;
  PlanningLane reference_lane;
  PlanningLane selected_lane;
  std::vector<Obstacle2D> obstacles;
  uint64 obstacle_sequence{0};
  float64 obstacle_observation_time_sec{0.0};
  float64 measured_speed_mps{0.0};
  float64 measured_yaw_rate_rps{0.0};
  OdomPose2D odom_pose;
};

// ==================== 플래닝 구조체 ====================
struct ObstaclePathRelation
{
  bool valid{false};
  std::size_t obstacle_id{0};
  float64 longitudinal_m{0.0};
  float64 lateral_m{0.0};
  Point2D projection;
};

struct PlanningParameters
{
  // 실차 footprint와 장애물 회피 상태기계. obstacle.radius는 이미 콘의
  // 안전 외곽을 나타낸다. 장애물 여유와 도로 경계 여유는 독립 파라미터다.
  float64 vehicle_half_length_m{0.135};
  float64 vehicle_half_width_m{0.0975};
  float64 road_edge_margin_m{0.0};
  float64 obstacle_clearance_margin_m{0.03};
  float64 avoidance_activation_x_m{1.40};
  std::size_t avoidance_confirm_frames{2U};
  std::size_t pass_confirm_frames{2U};
  float64 obstacle_match_distance_m{0.30};
};

// ==================== 출발 신호 게이트 ====================
// 출발 게이트. 파라미터는 **초 하나**다.
//
//   start_timeout_sec < 0   초록불이 latch 될 때까지 무한정 기다린다
//   start_timeout_sec = 0   신호등을 보지 않고 즉시 출발한다
//   start_timeout_sec > 0   그 시간 안에 초록이 오면 그때, 안 오면 시간 뒤 출발
//
// 이전에는 require_green_start / start_signal_topic / 노드 쪽 대기 로직이 따로
// 있었는데, 실제로 정해야 하는 것은 "신호등을 얼마나 기다릴 것인가" 하나뿐이다.
// 대회에서는 5 초쯤 주고, 신호등 없이 시험할 때는 0 을 준다.
class StartGate
{
public:
  StartGate() = default;
  explicit StartGate(float64 timeout_sec) noexcept
  : timeout_sec_(timeout_sec), released_(timeout_sec == 0.0) {}

  void Update(bool green) noexcept {released_ = released_ || green;}

  // 초록을 못 본 채 흐른 시간. 음수 timeout 은 시간으로 열리지 않는다.
  void Tick(float64 dt_sec) noexcept
  {
    if (released_ || timeout_sec_ < 0.0) {return;}
    waited_sec_ += dt_sec;
    if (waited_sec_ >= timeout_sec_) {
      released_ = true;
      timed_out_ = true;
    }
  }

  [[nodiscard]] bool released() const noexcept {return released_;}
  // 초록이 아니라 시간이 열었는가. 로그에서 둘을 구분하려고 남긴다.
  [[nodiscard]] bool timed_out() const noexcept {return timed_out_;}
  [[nodiscard]] float64 waited_sec() const noexcept {return waited_sec_;}

private:
  float64 timeout_sec_{-1.0};
  float64 waited_sec_{0.0};
  bool timed_out_{false};
  bool released_{false};
};

// ==================== 제어 구조체 ====================
struct ControlParameters
{
  float64 wheelbase_m{0.18};
  float64 control_point_offset_m{0.0};
  float64 cruise_speed_mps{0.10};
  // 코너·곡률 감속이 이 아래로는 못 내린다. 감속 자체는 필요하지만, 곡률
  // 한 프레임이 튀었다고 기어가면 랩타임만 잃고 안정성은 얻지 못한다 —
  // 조향에는 이미 자체 각도·변화율 제한이 있다. 0 이면 하한 없음.
  float64 minimum_speed_mps{0.0};
  float64 corner_speed_mps{0.06};
  float64 corner_slow_distance_m{0.65};
  float64 lookahead_min_m{0.12};
  float64 lookahead_max_m{0.40};
  float64 lookahead_speed_gain_sec{1.0};
  float64 corner_lookahead_m{0.06};
  // Adaptive Pure Pursuit는 활성 Stanley와 독립된 shadow 제어기다. 별도
  // 파라미터를 써서 shadow 튜닝이 실제 /cmd_vel을 바꾸지 않게 한다.
  float64 pure_pursuit_lookahead_min_m{0.25};
  float64 pure_pursuit_lookahead_max_m{0.45};
  float64 pure_pursuit_lookahead_speed_gain_sec{0.45};
  float64 minimum_confidence{0.50};
  float64 stanley_gain_low_speed{1.4};
  float64 stanley_gain_high_speed{0.1};
  float64 gain_speed_min_mps{0.0};
  float64 gain_speed_max_mps{1.0};
  float64 stanley_softening_mps{0.3};
  float64 maximum_speed_mps{0.30};
  float64 maximum_steering_angle_rad{0.3490658504};
  float64 maximum_steering_rate_rps{10.471975512};
  // max_speed=1.5, steering=20deg, a_y=2.5 speed cap에서 필요한
  // 2.25 rad/s에 약 10% 여유. 전방 곡률 속도 planner 도입 후 재계산한다.
  float64 maximum_yaw_rate_rps{2.50};
  float64 maximum_lateral_acceleration_mps2{2.50};
  float64 maximum_acceleration_mps2{0.25};
  float64 maximum_deceleration_mps2{0.50};
};

enum class PlanningStatus {kPlanned, kInvalidReference, kNoSafePath};

struct CandidatePath
{
  std::vector<Point2D> path;
  float64 lateral_offset_m{0.0};
  float64 drivable_area_cost{0.0};
  float64 obstacle_collision_ratio{0.0};
  float64 obstacle_collision_cost{0.0};
  float64 cost{0.0};
  bool collision{true};
  bool boundary_violation{false};
};

struct PlanningResult
{
  PlanningStatus status{PlanningStatus::kInvalidReference};
  PlanningLane selected_lane;
  float64 selected_lateral_offset_m{0.0};
  std::size_t candidate_count{0};
  std::size_t collision_free_count{0};
  std::vector<CandidatePath> candidates;
  ObstaclePathRelation blocking_obstacle;
  int preferred_avoidance_direction{0};  // +1=left, -1=right
  [[nodiscard]] bool valid() const noexcept {return status == PlanningStatus::kPlanned;}
};

enum class ControlStatus
{
  kTracking, kInvalidLane, kLowConfidence, kInvalidPath, kInvalidCorner, kInvalidInput
};

struct ControlCommand
{
  ControlStatus status{ControlStatus::kInvalidInput};
  float64 linear_velocity_mps{0.0};
  float64 angular_velocity_rps{0.0};
  float64 steering_angle_rad{0.0};
  float64 cross_track_error_m{0.0};
  float64 heading_error_rad{0.0};
  float64 stanley_gain{0.0};
  float64 lookahead_distance_m{0.0};
  Point2D target_point;
  [[nodiscard]] bool valid() const noexcept {return status == ControlStatus::kTracking;}
};

struct PathProjection
{
  bool valid{false}; float64 x{0.0}; float64 y{0.0};
  float64 tangent_x{1.0}; float64 tangent_y{0.0}; std::size_t segment_index{0};
};

struct PathTarget
{
  bool valid{false}; Point2D point; float64 tangent_x{1.0}; float64 tangent_y{0.0};
};

// 플래닝과 제어가 함께 사용하는 공용 수학·경로 함수 선언.
[[nodiscard]] bool IsFinite(float64 value) noexcept;
[[nodiscard]] float64 ClampValue(float64 value, float64 minimum, float64 maximum);
[[nodiscard]] float64 NormalizeAngle(float64 angle) noexcept;
[[nodiscard]] float64 Normalize2D(float64 x, float64 y) noexcept;
[[nodiscard]] PathProjection FindClosestPathProjection(
  const std::vector<Point2D> & path, float64 control_point_x);
[[nodiscard]] PathTarget FindLookaheadPathTarget(
  const std::vector<Point2D> & path, const PathProjection & projection,
  float64 lookahead_distance_m);
[[nodiscard]] float64 DynamicLookaheadDistance(
  float64 speed_mps, float64 minimum_lookahead_m,
  float64 maximum_lookahead_m, float64 speed_gain_sec);
[[nodiscard]] float64 InterpolateStanleyGain(
  float64 speed_mps, float64 minimum_speed_mps, float64 maximum_speed_mps,
  float64 low_speed_gain, float64 high_speed_gain);
[[nodiscard]] float64 BicycleYawRate(
  float64 linear_velocity_mps, float64 steering_angle_rad, float64 wheelbase_m);
[[nodiscard]] std::string_view PlanningStatusMessage(PlanningStatus status) noexcept;
[[nodiscard]] std::string_view TrackPathRoleName(TrackPathRole role) noexcept;
[[nodiscard]] std::string_view ControlStatusMessage(ControlStatus status) noexcept;

#endif  // AMET_PLANNING_CONTROL__GLOBAL__GLOBAL_HPP_
