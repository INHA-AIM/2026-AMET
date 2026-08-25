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

enum class LaneSource
{
  kNone, kYellow, kWhiteCenter, kWhiteLine1, kWhiteLine2, kWhiteLeft, kWhiteRight
};

struct PerceivedLaneGeometry
{
  PlanningLane yellow;
  PlanningLane white_left;
  PlanningLane white_center;
  PlanningLane white_line1;
  PlanningLane white_line2;
  PlanningLane white_right;
  DrivableGrid drivable_grid;
};

struct ReferenceLaneSelection
{
  LaneSource source{LaneSource::kNone};
  PlanningLane lane;
  [[nodiscard]] bool valid() const noexcept {return source != LaneSource::kNone && lane.valid;}
};

struct SharedDrivingState
{
  PerceivedLaneGeometry perceived_lanes;
  PlanningLane reference_lane;
  PlanningLane selected_lane;
  std::vector<Obstacle2D> obstacles;
  float64 measured_speed_mps{0.0};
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
  std::size_t candidate_path_count{11};
  float64 lateral_sample_spacing_m{0.06};
  float64 planning_horizon_m{1.20};
  float64 path_sample_spacing_m{0.04};
  float64 center_offset_weight{1.0};
  float64 smoothness_weight{0.15};
  float64 drivable_area_weight{5.0};
  float64 obstacle_collision_weight{100.0};
  float64 boundary_overrun_m{0.04};
  float64 avoidance_direction_weight{2.0};
  float64 obstacle_path_influence_m{0.25};
  float64 obstacle_preparation_distance_m{0.15};
  float64 minimum_lateral_shift_length_m{0.40};
  float64 long_preview_horizon_m{1.80};
  std::size_t preview_cost_spread_candidates{2U};
  float64 preview_cost_spread_decay{0.65};
};

// ==================== 출발 신호 게이트 ====================
class StartGate
{
public:
  explicit StartGate(bool require_green = true) noexcept : released_(!require_green) {}
  void Update(bool green) noexcept {released_ = released_ || green;}
  [[nodiscard]] bool released() const noexcept {return released_;}

private:
  bool released_{false};
};

// ==================== 제어 구조체 ====================
struct ControlParameters
{
  float64 wheelbase_m{0.18};
  float64 control_point_offset_m{0.0};
  float64 cruise_speed_mps{0.10};
  float64 corner_speed_mps{0.06};
  float64 corner_slow_distance_m{0.65};
  float64 lookahead_min_m{0.12};
  float64 lookahead_max_m{0.40};
  float64 lookahead_speed_gain_sec{1.0};
  float64 corner_lookahead_m{0.06};
  float64 minimum_confidence{0.50};
  float64 stanley_gain_low_speed{1.4};
  float64 stanley_gain_high_speed{0.1};
  float64 gain_speed_min_mps{0.0};
  float64 gain_speed_max_mps{1.0};
  float64 stanley_softening_mps{0.3};
  float64 maximum_speed_mps{0.30};
  float64 maximum_steering_angle_rad{0.3490658504};
  float64 maximum_steering_rate_rps{10.471975512};
  float64 maximum_yaw_rate_rps{0.80};
  float64 maximum_lateral_acceleration_mps2{0.40};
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

struct CornerPreview
{
  bool detected{false};
  float64 distance_m{0.0};
  float64 heading_change_rad{0.0};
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
[[nodiscard]] CornerPreview DetectCornerAhead(
  const std::vector<Point2D> & path, float64 preview_distance_m,
  float64 minimum_heading_change_rad);
[[nodiscard]] std::string_view PlanningStatusMessage(PlanningStatus status) noexcept;
[[nodiscard]] std::string_view LaneSourceName(LaneSource source) noexcept;
[[nodiscard]] std::string_view ControlStatusMessage(ControlStatus status) noexcept;

#endif  // AMET_PLANNING_CONTROL__GLOBAL__GLOBAL_HPP_
