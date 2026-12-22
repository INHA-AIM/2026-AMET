#include "Planning/avoidance_latch.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "Planning/path_conditioner.hpp"
#include "Planning/planning.hpp"

namespace
{

constexpr float64 kSweepSampleSpacingM = 0.02;
constexpr float64 kMinimumAvoidanceOffsetM = 0.02;
constexpr float64 kPassDistancePaddingM = 0.05;
constexpr float64 kPassTrackingLateralLimitM = 0.70;
constexpr float64 kObstacleSideToleranceM = 0.03;

float64 PointDistance(const Obstacle2D & first, const Obstacle2D & second)
{
  return std::hypot(first.x - second.x, first.y - second.y);
}

Obstacle2D PredictStationaryObstacle(
  const Obstacle2D & obstacle, float64 speed_mps, float64 yaw_rate_rps, float64 dt_sec)
{
  const float64 distance = speed_mps * dt_sec;
  const float64 yaw = yaw_rate_rps * dt_sec;
  const float64 cosine = std::cos(yaw);
  const float64 sine = std::sin(yaw);
  const float64 translated_x = obstacle.x - distance;
  return Obstacle2D{obstacle.id,
    cosine * translated_x + sine * obstacle.y,
    -sine * translated_x + cosine * obstacle.y,
    obstacle.radius};
}

std::optional<std::size_t> NearestMatch(
  const Obstacle2D & expected, const std::vector<Obstacle2D> & obstacles,
  float64 maximum_distance_m)
{
  std::optional<std::size_t> result;
  float64 best = maximum_distance_m;
  for (std::size_t index = 0U; index < obstacles.size(); ++index) {
    const float64 distance = PointDistance(expected, obstacles[index]);
    if (distance <= best) {best = distance; result = index;}
  }
  return result;
}

const TrackPathCandidate * CentreCandidate(const TrackPathPickResult & pick)
{
  for (const auto & candidate : pick.candidates) {
    if (candidate.role == TrackPathRole::kTrackCenter) {return &candidate;}
  }
  return nullptr;
}

TrackPathPickResult SelectCandidate(
  const TrackPathPickResult & base, const TrackPathCandidate & candidate)
{
  TrackPathPickResult result = base;
  result.valid = true;
  result.role = candidate.role;
  result.lane = candidate.lane;
  if (candidate.role != TrackPathRole::kTrackCenter) {
    result.lane.confidence = 1.0;
    result.lane.has_corner = false;
    result.lane.distance_to_corner_m = 0.0;
  }
  return result;
}

bool CandidateSweptClear(
  const TrackPathCandidate & candidate, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters)
{
  return candidate.clear &&
         IsSweptVehiclePathClear(candidate.lane.path, obstacles, parameters);
}

const TrackPathCandidate * BestAvoidanceCandidate(
  const TrackPathPickResult & pick, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters)
{
  const TrackPathCandidate * best = nullptr;
  for (const auto & candidate : pick.candidates) {
    if (candidate.mean_abs_offset_m <= kMinimumAvoidanceOffsetM ||
      !CandidateSweptClear(candidate, obstacles, parameters)) {continue;}
    if (best == nullptr || candidate.mean_abs_offset_m < best->mean_abs_offset_m) {
      best = &candidate;
    }
  }
  return best;
}

const TrackPathCandidate * HeldSideCandidate(
  const TrackPathPickResult & pick, TrackPathRole held_role, float64 held_offset_m,
  const std::vector<Obstacle2D> & obstacles, const PlanningParameters & parameters)
{
  // 같은 경로가 여전히 있으면 그것을 먼저 쓴다. 이렇게 해야 인지 경로 순서가
  // 조금 변해도 장애물 옆에서 한 단계 안쪽/바깥쪽으로 흔들리지 않는다.
  for (const auto & candidate : pick.candidates) {
    if (candidate.role == held_role &&
      CandidateSweptClear(candidate, obstacles, parameters)) {return &candidate;}
  }
  const float64 held_sign = held_offset_m >= 0.0 ? 1.0 : -1.0;
  const TrackPathCandidate * best = nullptr;
  float64 best_delta = std::numeric_limits<float64>::infinity();
  for (const auto & candidate : pick.candidates) {
    if (candidate.mean_abs_offset_m <= kMinimumAvoidanceOffsetM ||
      candidate.mean_offset_m * held_sign <= 0.0 ||
      !CandidateSweptClear(candidate, obstacles, parameters)) {continue;}
    const float64 delta = std::abs(candidate.mean_offset_m - held_offset_m);
    if (delta < best_delta) {best = &candidate; best_delta = delta;}
  }
  return best;
}

std::optional<Obstacle2D> BlockingCentreObstacle(
  const TrackPathPickResult & pick, const std::vector<Obstacle2D> & on_road,
  const PlanningParameters & parameters)
{
  const auto * centre = CentreCandidate(pick);
  if (centre == nullptr) {return std::nullopt;}
  std::optional<Obstacle2D> best;
  for (const auto & obstacle : on_road) {
    if (obstacle.x < 0.0 || obstacle.x > parameters.avoidance_activation_x_m) {continue;}
    if (PathObstacleClearance(centre->lane.path, {obstacle}) >=
      RequiredPathClearance(parameters)) {continue;}
    if (!best.has_value() || obstacle.x < best->x) {best = obstacle;}
  }
  return best;
}

float64 DistanceFromPointToVehicleRectangle(
  const Obstacle2D & obstacle, float64 pose_x, float64 pose_y, float64 heading,
  const PlanningParameters & parameters)
{
  const float64 dx = obstacle.x - pose_x;
  const float64 dy = obstacle.y - pose_y;
  const float64 cosine = std::cos(heading);
  const float64 sine = std::sin(heading);
  const float64 local_x = cosine * dx + sine * dy;
  const float64 local_y = -sine * dx + cosine * dy;
  const float64 outside_x = std::max(std::abs(local_x) - parameters.vehicle_half_length_m, 0.0);
  const float64 outside_y = std::max(std::abs(local_y) - parameters.vehicle_half_width_m, 0.0);
  return std::hypot(outside_x, outside_y);
}

bool ObstacleSafelyPastVehicle(
  const Obstacle2D & obstacle, float64 wheelbase_m,
  const PlanningParameters & parameters)
{
  const float64 rear_axle_x = -0.5 * wheelbase_m;
  const float64 edge_clearance =
    DistanceFromPointToVehicleRectangle(obstacle, 0.0, 0.0, 0.0, parameters) -
    obstacle.radius;
  return obstacle.x <= rear_axle_x &&
         edge_clearance >= parameters.obstacle_clearance_margin_m;
}

bool ObstacleOnActiveSide(const Obstacle2D & obstacle, float64 active_side_sign)
{
  if (active_side_sign == 0.0 ||
    obstacle.y * active_side_sign < -kObstacleSideToleranceM) {return false;}
  return std::abs(obstacle.y) <= kPassTrackingLateralLimitM;
}

void AddIfMissing(
  std::vector<Obstacle2D> & obstacles, const Obstacle2D & target, float64 match_distance_m)
{
  if (!NearestMatch(target, obstacles, match_distance_m).has_value()) {obstacles.push_back(target);}
}

}  // namespace

bool IsSweptVehiclePathClear(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters)
{
  if (path.empty()) {return false;}
  std::vector<Point2D> poses;
  poses.reserve(path.size() + 1U);
  poses.push_back(Point2D{0.0, 0.0});
  poses.insert(poses.end(), path.begin(), path.end());

  for (std::size_t segment = 1U; segment < poses.size(); ++segment) {
    const Point2D & from = poses[segment - 1U];
    const Point2D & to = poses[segment];
    const float64 dx = to.x - from.x;
    const float64 dy = to.y - from.y;
    const float64 length = std::hypot(dx, dy);
    if (length <= 1.0e-8) {continue;}
    const float64 heading = std::atan2(dy, dx);
    const std::size_t sample_count = std::max<std::size_t>(
      1U, static_cast<std::size_t>(std::ceil(length / kSweepSampleSpacingM)));
    for (std::size_t sample = 0U; sample <= sample_count; ++sample) {
      const float64 ratio = static_cast<float64>(sample) /
        static_cast<float64>(sample_count);
      const float64 pose_x = from.x + ratio * dx;
      const float64 pose_y = from.y + ratio * dy;
      for (const auto & obstacle : obstacles) {
        const float64 clearance = DistanceFromPointToVehicleRectangle(
          obstacle, pose_x, pose_y, heading, parameters) - obstacle.radius;
        if (clearance < parameters.obstacle_clearance_margin_m) {return false;}
      }
    }
  }
  return true;
}

AvoidanceDecision ObstacleAvoidanceLatch::Update(
  const PerceivedTrackGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters, uint64 obstacle_sequence,
  float64 observation_time_sec, float64 speed_mps, float64 yaw_rate_rps,
  float64 wheelbase_m)
{
  return Update(
    lanes, obstacles, parameters, PathConditionerParameters{}, obstacle_sequence,
    observation_time_sec, speed_mps, yaw_rate_rps, wheelbase_m);
}

AvoidanceDecision ObstacleAvoidanceLatch::Update(
  const PerceivedTrackGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters,
  const PathConditionerParameters & path_conditioner_parameters,
  uint64 obstacle_sequence, float64 observation_time_sec, float64 speed_mps,
  float64 yaw_rate_rps, float64 wheelbase_m)
{
  AvoidanceDecision decision;
  decision.phase = phase_;
  decision.active = phase_ == AvoidancePhase::kAvoiding ||
    phase_ == AvoidancePhase::kPassConfirm;
  decision.held_role = held_role_;
  decision.pass_tracking_active = decision.active;
  const auto on_road = KeepObstaclesOnRoad(obstacles, lanes);
  const TrackPathPickResult base = PickTrackPath(
    lanes, obstacles, parameters, path_conditioner_parameters);
  decision.pick = base;
  if (!base.valid) {return decision;}

  const bool new_scan = !has_observation_sequence_ ||
    obstacle_sequence != last_obstacle_sequence_;
  float64 observation_dt = 0.0;
  if (new_scan) {
    if (has_observation_sequence_) {
      observation_dt = std::clamp(
        observation_time_sec - last_observation_time_sec_, 0.0, 0.25);
    }
    last_obstacle_sequence_ = obstacle_sequence;
    last_observation_time_sec_ = observation_time_sec;
    has_observation_sequence_ = true;
  }

  if (phase_ == AvoidancePhase::kIdle || phase_ == AvoidancePhase::kCandidate) {
    if (new_scan) {
      const auto blocking = BlockingCentreObstacle(base, on_road, parameters);
      if (!blocking.has_value()) {
        phase_ = AvoidancePhase::kIdle;
        has_candidate_ = false;
        activation_confirm_count_ = 0U;
      } else if (has_candidate_) {
        const Obstacle2D expected = PredictStationaryObstacle(
          candidate_target_, speed_mps, yaw_rate_rps, observation_dt);
        if (PointDistance(expected, *blocking) <= parameters.obstacle_match_distance_m) {
          candidate_target_ = *blocking;
          ++activation_confirm_count_;
        } else {
          candidate_target_ = *blocking;
          activation_confirm_count_ = 1U;
        }
      } else {
        candidate_target_ = *blocking;
        has_candidate_ = true;
        activation_confirm_count_ = 1U;
      }
      if (has_candidate_) {phase_ = AvoidancePhase::kCandidate;}

      if (has_candidate_ &&
        activation_confirm_count_ >= parameters.avoidance_confirm_frames)
      {
        std::vector<Obstacle2D> collision_obstacles = on_road;
        AddIfMissing(collision_obstacles, candidate_target_,
          parameters.obstacle_match_distance_m * 0.5);
        const auto * selected = BestAvoidanceCandidate(
          base, collision_obstacles, parameters);
        active_obstacle_side_sign_ = candidate_target_.y >= 0.0 ? 1.0 : -1.0;
        remaining_pass_distance_m_ = std::max(
          0.0, candidate_target_.x + 0.5 * wheelbase_m) + kPassDistancePaddingM;
        pass_confirm_count_ = 0U;
        has_candidate_ = false;
        activation_confirm_count_ = 0U;
        phase_ = AvoidancePhase::kAvoiding;
        if (selected != nullptr) {
          held_role_ = selected->role;
          held_offset_m_ = selected->mean_offset_m;
        } else {
          held_role_ = TrackPathRole::kNone;
          held_offset_m_ = 0.0;
        }
      }
    }

    if (phase_ != AvoidancePhase::kAvoiding) {
      // 확인 중에는 경로를 한 프레임만 보고 바꾸지 않는다. 이전 상태가 IDLE이므로
      // 중앙 후보를 유지하고, 두 번째 독립 LiDAR scan에서만 회피를 시작한다.
      const auto * centre = CentreCandidate(base);
      if (centre != nullptr) {decision.pick = SelectCandidate(base, *centre);}
      decision.phase = phase_;
      decision.safe_to_drive = decision.pick.valid;
      decision.activation_confirm_count = activation_confirm_count_;
      return decision;
    }
  }

  if (new_scan) {
    remaining_pass_distance_m_ = std::max(
      0.0, remaining_pass_distance_m_ - std::max(0.0, speed_mps) * observation_dt);
    float64 closest_observed_remaining = std::numeric_limits<float64>::infinity();
    for (const auto & obstacle : obstacles) {
      if (!ObstacleOnActiveSide(obstacle, active_obstacle_side_sign_)) {continue;}
      if (ObstacleSafelyPastVehicle(obstacle, wheelbase_m, parameters)) {
        closest_observed_remaining = 0.0;
        break;
      }
      closest_observed_remaining = std::min(
        closest_observed_remaining,
        std::max(0.0, obstacle.x + 0.5 * wheelbase_m) + kPassDistancePaddingM);
    }
    if (IsFinite(closest_observed_remaining)) {
      // 다음 같은 쪽 콘이 보여도 남은 거리를 다시 늘리지 않는다. 현재 콘의
      // 관측 또는 odom 적분 중 더 먼저 통과하는 쪽만 사용한다.
      remaining_pass_distance_m_ = std::min(
        remaining_pass_distance_m_, closest_observed_remaining);
    }
    if (remaining_pass_distance_m_ <= 1.0e-6) {
      ++pass_confirm_count_;
    } else {
      pass_confirm_count_ = 0U;
    }
  }

  phase_ = pass_confirm_count_ > 0U ? AvoidancePhase::kPassConfirm :
    AvoidancePhase::kAvoiding;
  // 회피 시작 뒤에는 BEV road 판정에 의존하지 않고 raw LiDAR 계획 ROI 전체를
  // 현재 회피/복귀 경로의 swept collision 검사에 사용한다.
  std::vector<Obstacle2D> collision_obstacles =
    KeepNearbyLidarObstaclesForActiveAvoidance(obstacles);

  if (pass_confirm_count_ >= parameters.pass_confirm_frames) {
    // 먼저 실제 중앙 복귀 곡선 전체가 clear인지 본다. 다음 콘이 중앙을 막으면
    // queue/ID 추적 없이 그 프레임의 모든 LiDAR 장애물로 새 회피 쪽을 고른다.
    const auto * centre = CentreCandidate(base);
    if (centre != nullptr &&
      CandidateSweptClear(*centre, collision_obstacles, parameters))
    {
      decision.pick = SelectCandidate(base, *centre);
      Reset();
      decision.phase = AvoidancePhase::kIdle;
      decision.safe_to_drive = true;
      decision.active = false;
      decision.held_role = TrackPathRole::kNone;
      decision.pass_tracking_active = false;
      return decision;
    }
    const auto blocking = BlockingCentreObstacle(base, on_road, parameters);
    const auto * next_lane = BestAvoidanceCandidate(base, collision_obstacles, parameters);
    if (blocking.has_value() && next_lane != nullptr) {
      held_role_ = next_lane->role;
      held_offset_m_ = next_lane->mean_offset_m;
      active_obstacle_side_sign_ = blocking->y >= 0.0 ? 1.0 : -1.0;
      remaining_pass_distance_m_ = std::max(
        0.0, blocking->x + 0.5 * wheelbase_m) + kPassDistancePaddingM;
      pass_confirm_count_ = 0U;
      phase_ = AvoidancePhase::kAvoiding;
      decision.pick = SelectCandidate(base, *next_lane);
      decision.phase = phase_;
      decision.safe_to_drive = true;
      decision.active = true;
      decision.held_role = held_role_;
      decision.pass_tracking_active = true;
      return decision;
    }
  }

  const auto * held = HeldSideCandidate(
    base, held_role_, held_offset_m_, collision_obstacles, parameters);
  decision.phase = phase_;
  decision.active = true;
  decision.held_role = held_role_;
  decision.pass_confirm_count = pass_confirm_count_;
  decision.pass_tracking_active = true;
  if (held == nullptr) {
    decision.safe_to_drive = false;
    decision.pick.valid = false;
    return decision;
  }
  decision.pick = SelectCandidate(base, *held);
  decision.safe_to_drive = true;
  return decision;
}

void ObstacleAvoidanceLatch::Reset() noexcept
{
  phase_ = AvoidancePhase::kIdle;
  has_observation_sequence_ = false;
  has_candidate_ = false;
  activation_confirm_count_ = 0U;
  held_role_ = TrackPathRole::kNone;
  held_offset_m_ = 0.0;
  active_obstacle_side_sign_ = 0.0;
  remaining_pass_distance_m_ = 0.0;
  pass_confirm_count_ = 0U;
}

const char * AvoidancePhaseName(AvoidancePhase phase) noexcept
{
  switch (phase) {
    case AvoidancePhase::kIdle: return "idle";
    case AvoidancePhase::kCandidate: return "candidate";
    case AvoidancePhase::kAvoiding: return "avoiding";
    case AvoidancePhase::kPassConfirm: return "pass-confirm";
    default: return "unknown";
  }
}
