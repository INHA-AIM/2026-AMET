#ifndef AMET_PLANNING_CONTROL__PLANNING__PATH_MEMORY_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__PATH_MEMORY_HPP_

#include "Global/global.hpp"

// 과거 경로는 preview를 새로 만드는 정보가 아니다. 차가 전진하면 과거 점은
// 가까워진다. 이 메모리는 현재 프레임의 짧거나 비어 있는 꼬리를 0.4초 동안만
// 메워, 15 Hz 인지의 한두 프레임 dropout이 제어에 그대로 전달되지 않게 한다.
struct PathMemoryParameters
{
  bool enable{true};
  float64 retention_sec{0.40};
  // PP 최대 lookahead 0.40 m에 5 cm를 더한 값. 이보다 긴 현재 경로에는
  // 과거 점을 붙이지 않는다.
  float64 minimum_required_horizon_m{0.45};
  float64 minimum_append_gap_m{0.03};
  float64 maximum_pose_jump_m{0.50};
  float64 maximum_yaw_jump_rad{0.7853981634};
  // odom 보상 뒤에도 track center가 이보다 크게 움직이면 한 프레임의 인지
  // 점프로 보고 기존 corridor 전체를 유지한다. 이 값은 차로 중심 간격 0.175 m
  // 보다 작게 둬 한 프레임에 다른 차로로 순간이동하는 것을 막는다.
  float64 maximum_lateral_jump_m{0.10};
  float64 maximum_heading_jump_rad{0.3490658504};
  std::size_t jump_confirm_frames{2U};
};

struct PathMemoryReport
{
  std::size_t filled_lane_count{0U};
  std::size_t extended_lane_count{0U};
  std::size_t appended_point_count{0U};
  float64 oldest_used_age_sec{0.0};
  bool reset_for_pose_discontinuity{false};
  bool rejected_temporal_jump{false};
  std::size_t jump_confirmation_count{0U};
  float64 temporal_jump_distance_m{0.0};
  float64 temporal_jump_heading_rad{0.0};
};

void ValidatePathMemoryParameters(const PathMemoryParameters & parameters);

[[nodiscard]] Point2D TransformPointBetweenPoses(
  const Point2D & point, const OdomPose2D & old_pose,
  const OdomPose2D & current_pose) noexcept;

class TrackPathMemory
{
public:
  [[nodiscard]] PerceivedTrackGeometry Apply(
    const PerceivedTrackGeometry & current, const OdomPose2D & current_pose,
    float64 now_sec, const PathMemoryParameters & parameters,
    PathMemoryReport & report);

  void Reset() noexcept;

private:
  struct RememberedLane
  {
    PlanningLane lane;
    OdomPose2D pose;
    float64 observation_time_sec{0.0};
    uint64 frame_sequence{0U};
    bool valid{false};
  };

  void ApplyLane(
    const PlanningLane & current, PlanningLane & output,
    RememberedLane & memory, const OdomPose2D & current_pose,
    float64 now_sec, const PathMemoryParameters & parameters,
    PathMemoryReport & report);

  RememberedLane left_boundary_;
  RememberedLane left_lane_center_;
  RememberedLane track_center_;
  RememberedLane right_lane_center_;
  RememberedLane right_boundary_;
  RememberedLane pending_jump_center_;
  std::size_t pending_jump_confirm_count_{0U};
  OdomPose2D previous_pose_;
  float64 previous_time_sec_{0.0};
  bool has_previous_pose_{false};
};

#endif  // AMET_PLANNING_CONTROL__PLANNING__PATH_MEMORY_HPP_
