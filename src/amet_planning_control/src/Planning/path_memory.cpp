#include "Planning/path_memory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "Planning/planning.hpp"

namespace
{
constexpr float64 kMaximumJoinDistanceM = 0.20;
constexpr float64 kMinimumJoinTangentDot = 0.7071067812;  // 45 deg

float64 Distance(const Point2D & first, const Point2D & second) noexcept
{
  return std::hypot(second.x - first.x, second.y - first.y);
}

float64 PointSegmentDistance(
  const Point2D & point, const Point2D & from, const Point2D & to) noexcept
{
  const float64 dx = to.x - from.x;
  const float64 dy = to.y - from.y;
  const float64 squared = dx * dx + dy * dy;
  if (squared <= 1.0e-12) {return Distance(point, from);}
  const float64 ratio = std::clamp(
    ((point.x - from.x) * dx + (point.y - from.y) * dy) / squared, 0.0, 1.0);
  return std::hypot(
    point.x - (from.x + ratio * dx), point.y - (from.y + ratio * dy));
}

struct TemporalDifference
{
  bool valid{false};
  float64 median_distance_m{0.0};
  float64 heading_difference_rad{0.0};
};

TemporalDifference CompareLanes(
  const PlanningLane & current, const PlanningLane & reference)
{
  TemporalDifference result;
  if (!IsUsableReferenceLane(current) || !IsUsableReferenceLane(reference)) {return result;}
  std::vector<float64> distances;
  distances.reserve(current.path.size());
  for (const auto & point : current.path) {
    float64 nearest = std::numeric_limits<float64>::infinity();
    for (std::size_t index = 1U; index < reference.path.size(); ++index) {
      nearest = std::min(nearest,
        PointSegmentDistance(point, reference.path[index - 1U], reference.path[index]));
    }
    if (IsFinite(nearest)) {distances.push_back(nearest);}
  }
  if (distances.empty()) {return result;}
  std::sort(distances.begin(), distances.end());
  result.valid = true;
  result.median_distance_m = distances[distances.size() / 2U];
  result.heading_difference_rad = std::abs(NormalizeAngle(
    current.heading_rad - reference.heading_rad));
  return result;
}

bool IsConsistent(
  const TemporalDifference & difference, const PathMemoryParameters & parameters)
{
  return difference.valid &&
         difference.median_distance_m <= parameters.maximum_lateral_jump_m &&
         difference.heading_difference_rad <= parameters.maximum_heading_jump_rad;
}

float64 PathLengthFromOrigin(const std::vector<Point2D> & path) noexcept
{
  if (path.empty()) {return 0.0;}
  float64 length = std::hypot(path.front().x, path.front().y);
  for (std::size_t index = 1U; index < path.size(); ++index) {
    length += Distance(path[index - 1U], path[index]);
  }
  return length;
}

PlanningLane CarryLane(
  const PlanningLane & lane, const OdomPose2D & old_pose,
  const OdomPose2D & current_pose)
{
  PlanningLane carried = lane;
  for (auto & point : carried.path) {
    point = TransformPointBetweenPoses(point, old_pose, current_pose);
  }
  carried.path.erase(std::remove_if(carried.path.begin(), carried.path.end(),
    [](const Point2D & point) {
      return !IsFinite(point.x) || !IsFinite(point.y) || point.x < -0.05;
    }), carried.path.end());
  carried.valid = carried.valid && carried.path.size() >= 2U;
  carried.heading_rad = NormalizeAngle(lane.heading_rad + old_pose.yaw_rad - current_pose.yaw_rad);
  return carried;
}

std::size_t AppendFarTail(
  PlanningLane & current, const PlanningLane & carried, float64 minimum_gap)
{
  if (!IsUsableReferenceLane(current) || !IsUsableReferenceLane(carried)) {return 0U;}
  const Point2D current_end = current.path.back();
  std::size_t nearest_index = 0U;
  float64 nearest_distance = std::numeric_limits<float64>::infinity();
  for (std::size_t index = 0U; index < carried.path.size(); ++index) {
    const float64 distance = Distance(current_end, carried.path[index]);
    if (distance < nearest_distance) {
      nearest_distance = distance;
      nearest_index = index;
    }
  }

  if (nearest_distance > kMaximumJoinDistanceM ||
    nearest_index + 1U >= carried.path.size() || current.path.size() < 2U)
  {
    return 0U;
  }
  const Point2D & current_before = current.path[current.path.size() - 2U];
  const float64 current_dx = current_end.x - current_before.x;
  const float64 current_dy = current_end.y - current_before.y;
  const float64 carried_dx = carried.path[nearest_index + 1U].x - carried.path[nearest_index].x;
  const float64 carried_dy = carried.path[nearest_index + 1U].y - carried.path[nearest_index].y;
  const float64 tangent_denominator = std::hypot(current_dx, current_dy) *
    std::hypot(carried_dx, carried_dy);
  if (tangent_denominator <= 1.0e-8 ||
    (current_dx * carried_dx + current_dy * carried_dy) / tangent_denominator <
    kMinimumJoinTangentDot)
  {
    return 0U;
  }

  std::size_t appended = 0U;
  for (std::size_t index = nearest_index + 1U; index < carried.path.size(); ++index) {
    const Point2D & point = carried.path[index];
    if (Distance(current.path.back(), point) < minimum_gap) {continue;}
    current.path.push_back(point);
    ++appended;
  }
  return appended;
}
}  // namespace

void ValidatePathMemoryParameters(const PathMemoryParameters & parameters)
{
  if (!IsFinite(parameters.retention_sec) || parameters.retention_sec < 0.0 ||
    !IsFinite(parameters.minimum_required_horizon_m) ||
    parameters.minimum_required_horizon_m <= 0.0 ||
    !IsFinite(parameters.minimum_append_gap_m) || parameters.minimum_append_gap_m < 0.0 ||
    !IsFinite(parameters.maximum_pose_jump_m) || parameters.maximum_pose_jump_m <= 0.0 ||
    !IsFinite(parameters.maximum_yaw_jump_rad) || parameters.maximum_yaw_jump_rad <= 0.0 ||
    !IsFinite(parameters.maximum_lateral_jump_m) ||
    parameters.maximum_lateral_jump_m <= 0.0 ||
    !IsFinite(parameters.maximum_heading_jump_rad) ||
    parameters.maximum_heading_jump_rad <= 0.0 || parameters.jump_confirm_frames < 1U)
  {
    throw std::invalid_argument("invalid path memory parameters");
  }
}

Point2D TransformPointBetweenPoses(
  const Point2D & point, const OdomPose2D & old_pose,
  const OdomPose2D & current_pose) noexcept
{
  if (!old_pose.valid || !current_pose.valid) {return point;}
  const float64 old_cosine = std::cos(old_pose.yaw_rad);
  const float64 old_sine = std::sin(old_pose.yaw_rad);
  const float64 world_x = old_pose.x + old_cosine * point.x - old_sine * point.y;
  const float64 world_y = old_pose.y + old_sine * point.x + old_cosine * point.y;
  const float64 relative_x = world_x - current_pose.x;
  const float64 relative_y = world_y - current_pose.y;
  const float64 current_cosine = std::cos(current_pose.yaw_rad);
  const float64 current_sine = std::sin(current_pose.yaw_rad);
  return {
    current_cosine * relative_x + current_sine * relative_y,
    -current_sine * relative_x + current_cosine * relative_y};
}

void TrackPathMemory::Reset() noexcept
{
  left_boundary_ = RememberedLane{};
  left_lane_center_ = RememberedLane{};
  track_center_ = RememberedLane{};
  right_lane_center_ = RememberedLane{};
  right_boundary_ = RememberedLane{};
  pending_jump_center_ = RememberedLane{};
  pending_jump_confirm_count_ = 0U;
  previous_pose_ = OdomPose2D{};
  previous_time_sec_ = 0.0;
  has_previous_pose_ = false;
}

void TrackPathMemory::ApplyLane(
  const PlanningLane & current, PlanningLane & output, RememberedLane & memory,
  const OdomPose2D & current_pose, float64 now_sec,
  const PathMemoryParameters & parameters, PathMemoryReport & report)
{
  output = current;
  const bool current_usable = IsUsableReferenceLane(current);
  PlanningLane carried;
  float64 age = std::numeric_limits<float64>::infinity();
  if (memory.valid) {
    age = now_sec - memory.observation_time_sec;
    if (!IsFinite(age) || age < 0.0 || age > parameters.retention_sec) {
      memory = RememberedLane{};
    } else {
      carried = CarryLane(memory.lane, memory.pose, current_pose);
    }
  }

  const bool carried_usable = IsUsableReferenceLane(carried);
  if (!current_usable && carried_usable) {
    output = carried;
    ++report.filled_lane_count;
    report.oldest_used_age_sec = std::max(report.oldest_used_age_sec, age);
  } else if (current_usable && carried_usable &&
    PathLengthFromOrigin(current.path) < parameters.minimum_required_horizon_m &&
    PathLengthFromOrigin(current.path) + parameters.minimum_append_gap_m <
    PathLengthFromOrigin(carried.path))
  {
    const std::size_t appended = AppendFarTail(output, carried, parameters.minimum_append_gap_m);
    if (appended > 0U) {
      ++report.extended_lane_count;
      report.appended_point_count += appended;
      report.oldest_used_age_sec = std::max(report.oldest_used_age_sec, age);
    }
  }

  // 같은 프레임을 20 Hz 제어 타이머가 여러 번 읽어도 메모리 수명을 늘리지 않는다.
  // 새 관측이 충분히 길 때만 갈아 끼우고, 짧은 관측은 과거 긴 꼬리가 TTL 동안
  // 자연스럽게 만료되게 둔다.
  if (current_usable && (!memory.valid || current.frame_sequence != memory.frame_sequence)) {
    const float64 current_length = PathLengthFromOrigin(current.path);
    if (!memory.valid || current_length >= parameters.minimum_required_horizon_m) {
      memory.lane = current;
      memory.pose = current_pose;
      memory.observation_time_sec = now_sec;
      memory.frame_sequence = current.frame_sequence;
      memory.valid = true;
    }
  }
}

PerceivedTrackGeometry TrackPathMemory::Apply(
  const PerceivedTrackGeometry & current, const OdomPose2D & current_pose,
  float64 now_sec, const PathMemoryParameters & parameters,
  PathMemoryReport & report)
{
  report = PathMemoryReport{};
  if (!parameters.enable || parameters.retention_sec <= 0.0 ||
    !current_pose.valid || !IsFinite(now_sec))
  {
    Reset();
    return current;
  }

  if (has_previous_pose_) {
    const float64 translation = std::hypot(
      current_pose.x - previous_pose_.x, current_pose.y - previous_pose_.y);
    const float64 yaw_change = std::abs(NormalizeAngle(
      current_pose.yaw_rad - previous_pose_.yaw_rad));
    if (now_sec < previous_time_sec_ || translation > parameters.maximum_pose_jump_m ||
      yaw_change > parameters.maximum_yaw_jump_rad)
    {
      Reset();
      report.reset_for_pose_discontinuity = true;
    }
  }
  previous_pose_ = current_pose;
  previous_time_sec_ = now_sec;
  has_previous_pose_ = true;

  // 다섯 선은 하나의 corridor에서 파생된다. track center가 odom 보상된
  // 직전 corridor와 갑자기 달라지면 선별적으로 섞지 않고 다섯 선 전체를
  // 이전 프레임으로 유지한다. 같은 새 위치가 독립 인지 프레임 두 번에서
  // 반복돼야 실제 관측 변화로 받아들인다.
  const bool current_center_usable = IsUsableReferenceLane(current.track_center);
  const float64 centre_age = track_center_.valid ?
    now_sec - track_center_.observation_time_sec : std::numeric_limits<float64>::infinity();
  if (current_center_usable && track_center_.valid && IsFinite(centre_age) &&
    centre_age >= 0.0 && centre_age <= parameters.retention_sec &&
    current.track_center.frame_sequence != track_center_.frame_sequence)
  {
    const PlanningLane carried_center = CarryLane(
      track_center_.lane, track_center_.pose, current_pose);
    const TemporalDifference memory_difference = CompareLanes(
      current.track_center, carried_center);
    if (!IsConsistent(memory_difference, parameters)) {
      bool same_pending_jump = false;
      if (pending_jump_center_.valid &&
        current.track_center.frame_sequence != pending_jump_center_.frame_sequence)
      {
        const PlanningLane carried_pending = CarryLane(
          pending_jump_center_.lane, pending_jump_center_.pose, current_pose);
        same_pending_jump = IsConsistent(
          CompareLanes(current.track_center, carried_pending), parameters);
      }
      if (same_pending_jump) {
        ++pending_jump_confirm_count_;
      } else if (!pending_jump_center_.valid ||
        current.track_center.frame_sequence != pending_jump_center_.frame_sequence)
      {
        pending_jump_center_.lane = current.track_center;
        pending_jump_center_.pose = current_pose;
        pending_jump_center_.observation_time_sec = now_sec;
        pending_jump_center_.frame_sequence = current.track_center.frame_sequence;
        pending_jump_center_.valid = true;
        pending_jump_confirm_count_ = 1U;
      }
      report.jump_confirmation_count = pending_jump_confirm_count_;
      report.temporal_jump_distance_m = memory_difference.median_distance_m;
      report.temporal_jump_heading_rad = memory_difference.heading_difference_rad;
      if (pending_jump_confirm_count_ < parameters.jump_confirm_frames) {
        PerceivedTrackGeometry held = current;
        ApplyLane(PlanningLane{}, held.left_track_boundary, left_boundary_,
          current_pose, now_sec, parameters, report);
        ApplyLane(PlanningLane{}, held.left_lane_center, left_lane_center_,
          current_pose, now_sec, parameters, report);
        ApplyLane(PlanningLane{}, held.track_center, track_center_,
          current_pose, now_sec, parameters, report);
        ApplyLane(PlanningLane{}, held.right_lane_center, right_lane_center_,
          current_pose, now_sec, parameters, report);
        ApplyLane(PlanningLane{}, held.right_track_boundary, right_boundary_,
          current_pose, now_sec, parameters, report);
        held.drivable_grid = current.drivable_grid;
        report.rejected_temporal_jump = true;
        return held;
      }
    }
    pending_jump_center_ = RememberedLane{};
    pending_jump_confirm_count_ = 0U;
  } else if (current_center_usable && (!track_center_.valid || centre_age > parameters.retention_sec)) {
    pending_jump_center_ = RememberedLane{};
    pending_jump_confirm_count_ = 0U;
  }

  PerceivedTrackGeometry output = current;
  ApplyLane(current.left_track_boundary, output.left_track_boundary, left_boundary_,
    current_pose, now_sec, parameters, report);
  ApplyLane(current.left_lane_center, output.left_lane_center, left_lane_center_,
    current_pose, now_sec, parameters, report);
  ApplyLane(current.track_center, output.track_center, track_center_,
    current_pose, now_sec, parameters, report);
  ApplyLane(current.right_lane_center, output.right_lane_center, right_lane_center_,
    current_pose, now_sec, parameters, report);
  ApplyLane(current.right_track_boundary, output.right_track_boundary, right_boundary_,
    current_pose, now_sec, parameters, report);
  output.drivable_grid = current.drivable_grid;
  return output;
}
