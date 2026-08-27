#include "Planning/avoidance_latch.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

#include "Planning/planning.hpp"

namespace
{

constexpr float64 kSweepSampleSpacingM = 0.02;
constexpr float64 kMinimumAvoidanceOffsetM = 0.02;
constexpr float64 kRangeIncreaseToleranceM = 0.002;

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

const LanePickCandidate * CentreCandidate(const LanePickResult & pick)
{
  for (const auto & candidate : pick.candidates) {
    if (candidate.source == LaneSource::kYellow) {return &candidate;}
  }
  for (const auto & candidate : pick.candidates) {
    if (candidate.source == LaneSource::kWhiteCenter) {return &candidate;}
  }
  return nullptr;
}

LanePickResult SelectCandidate(
  const LanePickResult & base, const LanePickCandidate & candidate,
  const PerceivedLaneGeometry & lanes)
{
  LanePickResult result = base;
  result.valid = true;
  result.source = candidate.source;
  result.lane = *candidate.lane;
  result.lane.drivable_grid = lanes.drivable_grid;
  if (candidate.source != LaneSource::kYellow) {
    result.lane.confidence = 1.0;
    result.lane.has_corner = false;
    result.lane.distance_to_corner_m = 0.0;
  }
  return result;
}

bool CandidateSweptClear(
  const LanePickCandidate & candidate, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters)
{
  return candidate.clear && candidate.lane != nullptr &&
         IsSweptVehiclePathClear(candidate.lane->path, obstacles, parameters);
}

const LanePickCandidate * BestAvoidanceCandidate(
  const LanePickResult & pick, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters)
{
  const LanePickCandidate * best = nullptr;
  for (const auto & candidate : pick.candidates) {
    if (candidate.mean_abs_offset_m <= kMinimumAvoidanceOffsetM ||
      !CandidateSweptClear(candidate, obstacles, parameters)) {continue;}
    if (best == nullptr || candidate.mean_abs_offset_m < best->mean_abs_offset_m) {
      best = &candidate;
    }
  }
  return best;
}

const LanePickCandidate * HeldSideCandidate(
  const LanePickResult & pick, LaneSource held_source, float64 held_offset_m,
  const std::vector<Obstacle2D> & obstacles, const PlanningParameters & parameters)
{
  // 같은 경로가 여전히 있으면 그것을 먼저 쓴다. 이렇게 해야 인지 경로 순서가
  // 조금 변해도 장애물 옆에서 한 단계 안쪽/바깥쪽으로 흔들리지 않는다.
  for (const auto & candidate : pick.candidates) {
    if (candidate.source == held_source &&
      CandidateSweptClear(candidate, obstacles, parameters)) {return &candidate;}
  }
  const float64 held_sign = held_offset_m >= 0.0 ? 1.0 : -1.0;
  const LanePickCandidate * best = nullptr;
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
  const LanePickResult & pick, const std::vector<Obstacle2D> & on_road,
  const PlanningParameters & parameters, const Obstacle2D * exclude)
{
  const auto * centre = CentreCandidate(pick);
  if (centre == nullptr || centre->lane == nullptr) {return std::nullopt;}
  std::optional<Obstacle2D> best;
  for (const auto & obstacle : on_road) {
    if (obstacle.x < 0.0 || obstacle.x > parameters.avoidance_activation_x_m) {continue;}
    if (exclude != nullptr &&
      PointDistance(obstacle, *exclude) <= parameters.obstacle_match_distance_m) {continue;}
    if (PathObstacleClearance(centre->lane->path, {obstacle}) >=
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
  const Obstacle2D & obstacle, float64 wheelbase_m, bool range_increasing,
  const PlanningParameters & parameters)
{
  const float64 rear_axle_x = -0.5 * wheelbase_m;
  const float64 edge_clearance =
    DistanceFromPointToVehicleRectangle(obstacle, 0.0, 0.0, 0.0, parameters) -
    obstacle.radius;
  return obstacle.x <= rear_axle_x && range_increasing &&
         edge_clearance >= parameters.clearance_margin_m;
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
        if (clearance < parameters.clearance_margin_m) {return false;}
      }
    }
  }
  return true;
}

AvoidanceDecision ObstacleAvoidanceLatch::Update(
  const PerceivedLaneGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters, uint64 obstacle_sequence,
  float64 observation_time_sec, float64 speed_mps, float64 yaw_rate_rps,
  float64 wheelbase_m)
{
  AvoidanceDecision decision;
  const auto on_road = KeepObstaclesOnRoad(obstacles, lanes.drivable_grid);
  const LanePickResult base = PickLane(lanes, obstacles, parameters);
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
      const auto blocking = BlockingCentreObstacle(base, on_road, parameters, nullptr);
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
        active_target_ = candidate_target_;
        has_active_target_ = true;
        has_previous_active_range_ = true;
        previous_active_range_m_ = std::hypot(active_target_.x, active_target_.y);
        pass_confirm_count_ = 0U;
        has_candidate_ = false;
        activation_confirm_count_ = 0U;
        phase_ = AvoidancePhase::kAvoiding;
        if (selected != nullptr) {
          held_source_ = selected->source;
          held_offset_m_ = selected->mean_offset_m;
        } else {
          held_source_ = LaneSource::kNone;
          held_offset_m_ = 0.0;
        }
      }
    }

    if (phase_ != AvoidancePhase::kAvoiding) {
      // 확인 중에는 경로를 한 프레임만 보고 바꾸지 않는다. 이전 상태가 IDLE이므로
      // 중앙 후보를 유지하고, 두 번째 독립 LiDAR scan에서만 회피를 시작한다.
      const auto * centre = CentreCandidate(base);
      if (centre != nullptr) {decision.pick = SelectCandidate(base, *centre, lanes);}
      decision.phase = phase_;
      decision.safe_to_drive = decision.pick.valid;
      decision.activation_confirm_count = activation_confirm_count_;
      return decision;
    }
  }

  if (new_scan && has_active_target_) {
    const Obstacle2D expected = PredictStationaryObstacle(
      active_target_, speed_mps, yaw_rate_rps, observation_dt);
    const auto match = NearestMatch(expected, obstacles, parameters.obstacle_match_distance_m);
    if (match.has_value()) {
      active_target_ = obstacles[*match];
    } else {
      // 멀리 있는 다른 콘으로 target을 갈아끼우지 않는다. 잠깐 가려지면 차량
      // 운동만큼 예측해 같은 회피 경로를 계속 유지한다.
      active_target_ = expected;
    }

    // 다음 중앙 방해물은 현재 target과 별도로 두 프레임 확인해 둔다. 활성 target
    // 통과 전에는 이 큐가 어느 쪽에 있든 held 경로를 바꾸지 않는다.
    const auto queued = BlockingCentreObstacle(base, on_road, parameters, &active_target_);
    if (queued.has_value()) {
      if (has_queued_target_) {
        const Obstacle2D expected_queue = PredictStationaryObstacle(
          queued_target_, speed_mps, yaw_rate_rps, observation_dt);
        if (PointDistance(expected_queue, *queued) <= parameters.obstacle_match_distance_m) {
          queued_target_ = *queued;
          ++queued_confirm_count_;
        } else {
          queued_target_ = *queued;
          queued_confirm_count_ = 1U;
        }
      } else {
        queued_target_ = *queued;
        has_queued_target_ = true;
        queued_confirm_count_ = 1U;
      }
    } else {
      has_queued_target_ = false;
      queued_confirm_count_ = 0U;
    }

    // 클러스터가 차체 옆에서 한두 scan 가려져도 같은 정지 장애물을 odom으로
    // 계속 옮긴다. 다른 콘으로 대체하지는 않으며, 예측 위치까지 뒤차축과 차체
    // 직사각형 여유 조건을 모두 만족해야 하므로 단순 timeout 해제는 아니다.
    const float64 range = std::hypot(active_target_.x, active_target_.y);
    const bool range_increasing = has_previous_active_range_ &&
      range > previous_active_range_m_ + kRangeIncreaseToleranceM;
    previous_active_range_m_ = range;
    has_previous_active_range_ = true;
    if (ObstacleSafelyPastVehicle(
        active_target_, wheelbase_m, range_increasing, parameters))
    {
      ++pass_confirm_count_;
    } else {
      pass_confirm_count_ = 0U;
    }
  }

  phase_ = pass_confirm_count_ > 0U ? AvoidancePhase::kPassConfirm :
    AvoidancePhase::kAvoiding;
  std::vector<Obstacle2D> collision_obstacles = on_road;
  if (has_active_target_) {
    AddIfMissing(collision_obstacles, active_target_,
      parameters.obstacle_match_distance_m * 0.5);
  }

  if (pass_confirm_count_ >= parameters.pass_confirm_frames) {
    const bool next_confirmed = has_queued_target_ &&
      queued_confirm_count_ >= parameters.avoidance_confirm_frames;
    if (next_confirmed) {
      AddIfMissing(collision_obstacles, queued_target_,
        parameters.obstacle_match_distance_m * 0.5);
      const auto * next_lane = BestAvoidanceCandidate(base, collision_obstacles, parameters);
      if (next_lane != nullptr) {
        active_target_ = queued_target_;
        held_source_ = next_lane->source;
        held_offset_m_ = next_lane->mean_offset_m;
        previous_active_range_m_ = std::hypot(active_target_.x, active_target_.y);
        has_previous_active_range_ = true;
        pass_confirm_count_ = 0U;
        has_queued_target_ = false;
        queued_confirm_count_ = 0U;
        phase_ = AvoidancePhase::kAvoiding;
        decision.pick = SelectCandidate(base, *next_lane, lanes);
        decision.phase = phase_;
        decision.safe_to_drive = true;
        decision.active = true;
        return decision;
      }
      // 다음 콘을 피할 안전한 전환이 없으면 원래 쪽을 유지하거나 정지한다.
    } else {
      const auto * centre = CentreCandidate(base);
      if (centre != nullptr &&
        CandidateSweptClear(*centre, collision_obstacles, parameters))
      {
        decision.pick = SelectCandidate(base, *centre, lanes);
        Reset();
        decision.phase = AvoidancePhase::kIdle;
        decision.safe_to_drive = true;
        decision.active = false;
        return decision;
      }
    }
  }

  const auto * held = HeldSideCandidate(
    base, held_source_, held_offset_m_, collision_obstacles, parameters);
  decision.phase = phase_;
  decision.active = true;
  decision.pass_confirm_count = pass_confirm_count_;
  if (held == nullptr) {
    decision.safe_to_drive = false;
    decision.pick.valid = false;
    return decision;
  }
  decision.pick = SelectCandidate(base, *held, lanes);
  decision.safe_to_drive = true;
  return decision;
}

void ObstacleAvoidanceLatch::Reset() noexcept
{
  phase_ = AvoidancePhase::kIdle;
  has_observation_sequence_ = false;
  has_candidate_ = false;
  activation_confirm_count_ = 0U;
  has_active_target_ = false;
  held_source_ = LaneSource::kNone;
  held_offset_m_ = 0.0;
  has_previous_active_range_ = false;
  previous_active_range_m_ = 0.0;
  pass_confirm_count_ = 0U;
  has_queued_target_ = false;
  queued_confirm_count_ = 0U;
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
