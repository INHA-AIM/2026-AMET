#include "Corridor/corridor.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
constexpr std::size_t kBezierSamples = 21U;

Point2D Add(const Point2D & a, const Point2D & b) {return {a.x + b.x, a.y + b.y};}
Point2D Sub(const Point2D & a, const Point2D & b) {return {a.x - b.x, a.y - b.y};}
Point2D Scale(const Point2D & a, float64 s) {return {a.x * s, a.y * s};}
float64 Cross(const Point2D & a, const Point2D & b) {return a.x * b.y - a.y * b.x;}
float64 Norm(const Point2D & a) {return std::hypot(a.x, a.y);}

Point2D UnitTangent(const std::vector<CorridorSample> & corridor, std::size_t index)
{
  Point2D tangent;
  if (index == 0U) tangent = corridor[1U].center;
  else if (index + 1U >= corridor.size()) tangent = Sub(corridor[index].center, corridor[index - 1U].center);
  else tangent = Sub(corridor[index + 1U].center, corridor[index - 1U].center);
  const float64 length = Norm(tangent);
  return length > 1.0e-8 ? Scale(tangent, 1.0 / length) : Point2D{1.0, 0.0};
}

bool SegmentsIntersect(const Point2D & a, const Point2D & b, const Point2D & c, const Point2D & d)
{
  const auto side = [](const Point2D & p, const Point2D & q, const Point2D & r) {
      return Cross(Sub(q, p), Sub(r, p));
    };
  const float64 ab_c = side(a, b, c), ab_d = side(a, b, d);
  const float64 cd_a = side(c, d, a), cd_b = side(c, d, b);
  return ab_c * ab_d < -1.0e-10 && cd_a * cd_b < -1.0e-10;
}

float64 MaximumDiscreteCurvature(const std::vector<Point2D> & path)
{
  float64 maximum = 0.0;
  for (std::size_t i = 1U; i + 1U < path.size(); ++i) {
    const Point2D a = Sub(path[i], path[i - 1U]);
    const Point2D b = Sub(path[i + 1U], path[i]);
    const Point2D chord = Sub(path[i + 1U], path[i - 1U]);
    const float64 denominator = Norm(a) * Norm(b) * Norm(chord);
    if (denominator > 1.0e-9) maximum = std::max(maximum, 2.0 * std::abs(Cross(a, b)) / denominator);
  }
  return maximum;
}

bool HasOrderOrIntersectionFailure(const std::vector<Point2D> & path)
{
  float64 previous_radius = 0.0;
  for (std::size_t i = 1U; i < path.size(); ++i) {
    const float64 radius = Norm(path[i]);
    if (radius + 0.025 < previous_radius || Norm(Sub(path[i], path[i - 1U])) < 1.0e-5) return true;
    previous_radius = radius;
  }
  for (std::size_t i = 0U; i + 1U < path.size(); ++i) {
    for (std::size_t j = i + 2U; j + 1U < path.size(); ++j) {
      if (j == i + 1U) continue;
      if (SegmentsIntersect(path[i], path[i + 1U], path[j], path[j + 1U])) return true;
    }
  }
  return false;
}

bool InsideCorridor(
  const Point2D & point, const std::vector<CorridorSample> & corridor,
  float64 required_margin)
{
  if (point.x < 0.12) return true;
  std::size_t nearest = 0U;
  float64 nearest_distance = std::numeric_limits<float64>::infinity();
  for (std::size_t i = 0U; i < corridor.size(); ++i) {
    const float64 distance = Norm(Sub(point, corridor[i].center));
    if (distance < nearest_distance) {nearest = i; nearest_distance = distance;}
  }
  const Point2D tangent = UnitTangent(corridor, nearest);
  const float64 lateral = Cross(tangent, Sub(point, corridor[nearest].center));
  return lateral <= corridor[nearest].left_clearance_m - required_margin &&
         lateral >= -(corridor[nearest].right_clearance_m - required_margin);
}

bool Collides(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles,
  float64 detection_range, float64 vehicle_radius)
{
  for (const auto & obstacle : obstacles) {
    if (obstacle.x < -0.15 || std::hypot(obstacle.x, obstacle.y) > detection_range) continue;
    const float64 radius = vehicle_radius + std::max(0.0, obstacle.radius);
    for (const auto & point : path) {
      if (std::hypot(point.x - obstacle.x, point.y - obstacle.y) <= radius) return true;
    }
  }
  return false;
}

float64 PotentialCost(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles,
  float64 detection_range, float64 vehicle_radius)
{
  float64 cost = 0.0;
  for (const auto & obstacle : obstacles) {
    if (obstacle.x < -0.15 || std::hypot(obstacle.x, obstacle.y) > detection_range) continue;
    float64 minimum = std::numeric_limits<float64>::infinity();
    for (const auto & point : path) {
      minimum = std::min(minimum, std::hypot(point.x - obstacle.x, point.y - obstacle.y));
    }
    const float64 clearance = std::max(0.01, minimum - vehicle_radius - std::max(0.0, obstacle.radius));
    cost += 1.0 / (clearance * clearance);
  }
  return cost;
}

ControlCommand LimitedCommand(
  float64 requested_steering, float64 desired_speed, float64 previous_speed,
  float64 previous_steering, float64 dt, const CorridorParameters & p)
{
  ControlCommand command;
  command.status = ControlStatus::kTracking;
  const float64 steering_change = p.maximum_steering_rate_rps * dt;
  command.steering_angle_rad = ClampValue(
    ClampValue(requested_steering, -p.maximum_steering_angle_rad, p.maximum_steering_angle_rad),
    previous_steering - steering_change, previous_steering + steering_change);
  const float64 curvature = std::tan(command.steering_angle_rad) / p.wheelbase_m;
  if (std::abs(curvature) > c_MIN_CURVATURE) {
    desired_speed = std::min(desired_speed, std::sqrt(p.maximum_lateral_acceleration_mps2 / std::abs(curvature)));
    desired_speed = std::min(desired_speed, p.maximum_yaw_rate_rps / std::abs(curvature));
  }
  previous_speed = ClampValue(previous_speed, 0.0, p.cruise_speed_mps);
  const float64 upper_speed = std::min(
    desired_speed, std::min(p.cruise_speed_mps, previous_speed + p.maximum_acceleration_mps2 * dt));
  // A lateral-acceleration/yaw safety cap overrides comfortable deceleration.
  const float64 lower_speed = std::min(
    upper_speed, std::max(0.0, previous_speed - p.maximum_deceleration_mps2 * dt));
  command.linear_velocity_mps = ClampValue(desired_speed, lower_speed, upper_speed);
  command.angular_velocity_rps = ClampValue(BicycleYawRate(
    command.linear_velocity_mps, command.steering_angle_rad, p.wheelbase_m),
    -p.maximum_yaw_rate_rps, p.maximum_yaw_rate_rps);
  return command;
}
}  // namespace

void ValidateCorridorParameters(const CorridorParameters & p)
{
  const std::array<float64, 17> positive{{
    p.wheelbase_m, p.cruise_speed_mps, p.maximum_steering_angle_rad,
    p.maximum_steering_rate_rps, p.maximum_yaw_rate_rps,
    p.maximum_lateral_acceleration_mps2, p.maximum_acceleration_mps2,
    p.maximum_deceleration_mps2, p.maximum_curvature_m_inv,
    p.vehicle_radius_m, p.boundary_margin_m, p.maximum_terminal_offset_m,
    p.obstacle_reaction_time_sec, p.obstacle_detection_min_m,
    p.obstacle_detection_max_m, p.obstacle_braking_deceleration_mps2,
    p.degraded_maximum_speed_mps}};
  if (std::any_of(positive.begin(), positive.end(), [](float64 v) {return !IsFinite(v) || v <= 0.0;})) {
    throw std::invalid_argument("corridor parameters must be finite and positive");
  }
  if (p.obstacle_detection_max_m < p.obstacle_detection_min_m ||
    p.degraded_maximum_speed_mps > p.cruise_speed_mps) {
    throw std::invalid_argument("invalid corridor parameter range");
  }
}

float64 SpeedDependentObstacleRange(float64 speed, const CorridorParameters & p)
{
  speed = std::max(0.0, std::abs(speed));
  const float64 range = p.obstacle_detection_min_m + p.obstacle_reaction_time_sec * speed +
    speed * speed / (2.0 * p.obstacle_braking_deceleration_mps2);
  return ClampValue(range, p.obstacle_detection_min_m, p.obstacle_detection_max_m);
}

CorridorCandidate FitCorridorBezier(
  const std::vector<CorridorSample> & corridor, std::size_t count,
  float64 offset, const std::vector<Obstacle2D> & obstacles,
  float64 detection_range, const CorridorParameters & p)
{
  CorridorCandidate result;
  result.terminal_offset_m = offset;
  if (count < 4U || count > corridor.size()) return result;
  std::vector<CorridorSample> used(corridor.begin(), corridor.begin() + count);
  const Point2D p0{0.0, 0.0}, p1{0.20, 0.0};
  const Point2D tangent = UnitTangent(used, used.size() - 1U);
  const Point2D normal{-tangent.y, tangent.x};
  const Point2D p3 = Add(used.back().center, Scale(normal, offset));
  std::vector<float64> arc(count + 1U, 0.0);
  Point2D previous = p0;
  for (std::size_t i = 0U; i < count; ++i) {
    arc[i + 1U] = arc[i] + Norm(Sub(used[i].center, previous));
    previous = used[i].center;
  }
  if (arc.back() < 0.25) return result;
  Point2D numerator{};
  float64 denominator = 0.0;
  for (std::size_t i = 0U; i < count; ++i) {
    const float64 t = arc[i + 1U] / arc.back();
    const float64 one = 1.0 - t;
    const float64 coefficient = 3.0 * one * t * t;
    const float64 weight = 1.5 - 0.5 * t;
    const Point2D desired = Add(used[i].center, Scale(normal, offset * t * t));
    const Point2D fixed = Add(Scale(p0, one * one * one),
      Add(Scale(p1, 3.0 * one * one * t), Scale(p3, t * t * t)));
    numerator = Add(numerator, Scale(Sub(desired, fixed), weight * coefficient));
    denominator += weight * coefficient * coefficient;
  }
  if (denominator < 1.0e-9) return result;
  const Point2D p2 = Scale(numerator, 1.0 / denominator);
  result.path.reserve(kBezierSamples);
  for (std::size_t i = 0U; i < kBezierSamples; ++i) {
    const float64 t = static_cast<float64>(i) / static_cast<float64>(kBezierSamples - 1U);
    const float64 one = 1.0 - t;
    result.path.push_back(Add(
      Add(Scale(p0, one * one * one), Scale(p1, 3.0 * one * one * t)),
      Add(Scale(p2, 3.0 * one * t * t), Scale(p3, t * t * t))));
  }
  if (HasOrderOrIntersectionFailure(result.path)) {result.status = CorridorPlanStatus::kOrderViolation; return result;}
  const float64 required = p.vehicle_radius_m + p.boundary_margin_m;
  if (std::any_of(result.path.begin(), result.path.end(), [&](const Point2D & point) {
      return !InsideCorridor(point, used, required);
    })) {result.status = CorridorPlanStatus::kBoundaryViolation; return result;}
  result.maximum_curvature_m_inv = MaximumDiscreteCurvature(result.path);
  if (result.maximum_curvature_m_inv > p.maximum_curvature_m_inv) {
    result.status = CorridorPlanStatus::kCurvatureViolation; return result;
  }
  if (Collides(result.path, obstacles, detection_range, p.vehicle_radius_m)) {
    result.status = CorridorPlanStatus::kObstacleCollision; return result;
  }
  result.cost = std::abs(offset) + 0.08 * result.maximum_curvature_m_inv +
    p.potential_field_weight * PotentialCost(result.path, obstacles, detection_range, p.vehicle_radius_m);
  result.status = CorridorPlanStatus::kPlanned;
  result.valid = true;
  return result;
}

CorridorPlan PlanRoadCorridor(
  const std::vector<CorridorSample> & corridor, const std::vector<Obstacle2D> & obstacles,
  float64 speed, float64 previous_offset, int latch, const CorridorParameters & p)
{
  CorridorPlan plan;
  plan.obstacle_detection_range_m = SpeedDependentObstacleRange(speed, p);
  if (corridor.size() < 4U) return plan;
  float64 left_available = p.maximum_terminal_offset_m;
  float64 right_available = p.maximum_terminal_offset_m;
  const float64 required = p.vehicle_radius_m + p.boundary_margin_m;
  for (const auto & point : corridor) {
    left_available = std::min(left_available, point.left_clearance_m - required);
    right_available = std::min(right_available, point.right_clearance_m - required);
  }
  left_available = std::max(0.0, left_available);
  right_available = std::max(0.0, right_available);
  const std::array<float64, 5> offsets{{0.0, 0.5 * left_available, left_available,
    -0.5 * right_available, -right_available}};
  float64 best_cost = std::numeric_limits<float64>::infinity();
  for (const float64 offset : offsets) {
    CorridorCandidate candidate;
    candidate.terminal_offset_m = offset;
    if ((latch > 0 && offset < -1.0e-4) || (latch < 0 && offset > 1.0e-4)) {
      candidate.status = CorridorPlanStatus::kNoSafePath;
      plan.candidates.push_back(candidate);
      continue;
    }
    for (std::size_t count = corridor.size(); count >= 4U; --count) {
      candidate = FitCorridorBezier(corridor, count, offset, obstacles,
        plan.obstacle_detection_range_m, p);
      if (candidate.valid) break;
      // Never make a colliding path appear safe by shortening its horizon.
      if (candidate.status == CorridorPlanStatus::kObstacleCollision) break;
      if (count == 4U) break;
    }
    if (candidate.valid) {
      candidate.cost += p.previous_offset_weight * std::abs(offset - previous_offset);
      if (candidate.cost < best_cost) {best_cost = candidate.cost; plan.selected = candidate;}
    }
    plan.candidates.push_back(candidate);
  }
  plan.status = plan.selected.valid ? CorridorPlanStatus::kPlanned : CorridorPlanStatus::kNoSafePath;
  return plan;
}

ControlCommand SurfaceTargetControl(
  const Point2D & target, float64 previous_speed, float64 previous_steering,
  float64 dt, const CorridorParameters & p)
{
  if (!IsFinite(target.x) || !IsFinite(target.y) || target.x <= 0.0 || dt <= 0.0) return {};
  const float64 requested = std::atan2(target.y, target.x);
  auto command = LimitedCommand(requested, p.cruise_speed_mps,
    previous_speed, previous_steering, dt, p);
  command.target_point = target;
  command.lookahead_distance_m = Norm(target);
  return command;
}

ControlCommand AdaptivePurePursuit(
  const CorridorCandidate & candidate, float64 measured_speed, float64 previous_speed,
  float64 previous_steering, float64 dt, bool degraded, const CorridorParameters & p)
{
  if (!candidate.valid || candidate.path.size() < 2U || !IsFinite(measured_speed) || dt <= 0.0) return {};
  const float64 lookahead = ClampValue(0.25 + 0.45 * std::abs(measured_speed), 0.25, 0.45);
  Point2D target = candidate.path.back();
  for (const auto & point : candidate.path) {
    if (Norm(point) >= lookahead) {target = point; break;}
  }
  const float64 distance_squared = target.x * target.x + target.y * target.y;
  if (distance_squared < 1.0e-6) return {};
  const float64 curvature = 2.0 * target.y / distance_squared;
  float64 desired_speed = degraded ?
    std::min(p.degraded_maximum_speed_mps, p.cruise_speed_mps) : p.cruise_speed_mps;
  if (candidate.maximum_curvature_m_inv > c_MIN_CURVATURE) {
    desired_speed = std::min(desired_speed,
      std::sqrt(p.maximum_lateral_acceleration_mps2 / candidate.maximum_curvature_m_inv));
    desired_speed = std::min(desired_speed,
      p.maximum_yaw_rate_rps / candidate.maximum_curvature_m_inv);
  }
  auto command = LimitedCommand(std::atan(p.wheelbase_m * curvature), desired_speed,
    previous_speed, previous_steering, dt, p);
  command.target_point = target;
  command.lookahead_distance_m = lookahead;
  return command;
}

std::string_view CorridorPlanStatusMessage(CorridorPlanStatus status) noexcept
{
  switch (status) {
    case CorridorPlanStatus::kPlanned: return "planned";
    case CorridorPlanStatus::kInvalidCorridor: return "invalid corridor";
    case CorridorPlanStatus::kBoundaryViolation: return "boundary violation";
    case CorridorPlanStatus::kCurvatureViolation: return "curvature violation";
    case CorridorPlanStatus::kOrderViolation: return "path order violation";
    case CorridorPlanStatus::kObstacleCollision: return "obstacle collision";
    case CorridorPlanStatus::kNoSafePath: return "no safe path";
  }
  return "unknown";
}
