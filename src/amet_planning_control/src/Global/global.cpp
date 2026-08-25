#include "Global/global.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

using namespace std;

namespace
{
constexpr float64 kDuplicatePointDistanceSquared = 1.0e-12;

struct RouteProjection
{
  bool valid{false};
  std::size_t segment_index{0U};
  Point2D point;
  float64 distance_squared{std::numeric_limits<float64>::infinity()};
};

float64 SquaredDistance(const Point2D & first, const Point2D & second)
{
  const float64 dx = second.x - first.x;
  const float64 dy = second.y - first.y;
  return dx * dx + dy * dy;
}

bool IsFinitePoint(const Point2D & point)
{
  return IsFinite(point.x) && IsFinite(point.y);
}

void SkipWhitespace(const std::string & text, std::size_t & position)
{
  while (position < text.size() &&
    std::isspace(static_cast<unsigned char>(text[position])) != 0)
  {
    ++position;
  }
}

void ExpectCharacter(
  const std::string & text, std::size_t & position,
  char expected, const char * context)
{
  SkipWhitespace(text, position);
  if (position >= text.size() || text[position] != expected) {
    throw std::runtime_error(
            std::string("invalid route waypoints: expected '") + expected + "' " + context);
  }
  ++position;
}

float64 ParseNumber(const std::string & text, std::size_t & position)
{
  SkipWhitespace(text, position);
  if (position >= text.size()) {
    throw std::runtime_error("invalid route waypoints: expected number");
  }
  char * end = nullptr;
  const char * start = text.c_str() + position;
  const float64 value = std::strtod(start, &end);
  if (end == start || !IsFinite(value)) {
    throw std::runtime_error("invalid route waypoints: number must be finite");
  }
  position += static_cast<std::size_t>(end - start);
  return value;
}

RouteProjection FindClosestClosedRouteProjection(
  const std::vector<Point2D> & route,
  const Point2D & vehicle)
{
  RouteProjection closest;
  for (std::size_t index = 0U; index < route.size(); ++index) {
    const Point2D & start = route[index];
    const Point2D & end = route[(index + 1U) % route.size()];
    const float64 dx = end.x - start.x;
    const float64 dy = end.y - start.y;
    const float64 length_squared = dx * dx + dy * dy;
    if (length_squared <= kDuplicatePointDistanceSquared) {
      continue;
    }

    const float64 ratio = std::clamp(
      ((vehicle.x - start.x) * dx + (vehicle.y - start.y) * dy) / length_squared,
      0.0, 1.0);
    const Point2D projected{start.x + ratio * dx, start.y + ratio * dy};
    const float64 distance_squared = SquaredDistance(vehicle, projected);
    if (distance_squared < closest.distance_squared) {
      closest.valid = true;
      closest.segment_index = index;
      closest.point = projected;
      closest.distance_squared = distance_squared;
    }
  }
  return closest;
}

Point2D MapToVehicle(const Point2D & map_point, const VehiclePose2D & pose)
{
  const float64 dx = map_point.x - pose.x;
  const float64 dy = map_point.y - pose.y;
  const float64 cosine = std::cos(pose.yaw_rad);
  const float64 sine = std::sin(pose.yaw_rad);
  return Point2D{
    cosine * dx + sine * dy,
    -sine * dx + cosine * dy};
}
}  // namespace

bool IsFinite(float64 value) noexcept
{
  return std::isfinite(value);
}

float64 ClampValue(float64 value, float64 minimum, float64 maximum)
{
  if (!IsFinite(value) || !IsFinite(minimum) || !IsFinite(maximum) || minimum > maximum) {
    throw std::invalid_argument("ClampValue received an invalid range or value");
  }
  return std::clamp(value, minimum, maximum);
}

float64 NormalizeAngle(float64 angle) noexcept
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

float64 Normalize2D(float64 x, float64 y) noexcept
{
  return std::hypot(x, y);
}

std::vector<Point2D> LoadRouteWaypoints(const std::string & route_file)
{
  if (route_file.empty()) {
    throw std::invalid_argument("route_file must not be empty");
  }

  std::ifstream stream(route_file);
  if (!stream) {
    throw std::runtime_error("cannot open route file: " + route_file);
  }

  std::ostringstream buffer;
  buffer << stream.rdbuf();
  const std::string document = buffer.str();
  const std::string key = "\"waypoints\"";
  std::size_t position = document.find(key);
  if (position == std::string::npos) {
    throw std::runtime_error("route file has no waypoints array: " + route_file);
  }
  position = document.find(':', position + key.size());
  if (position == std::string::npos) {
    throw std::runtime_error("route waypoints key has no value: " + route_file);
  }
  ++position;
  ExpectCharacter(document, position, '[', "after waypoints key");

  std::vector<Point2D> route;
  while (true) {
    SkipWhitespace(document, position);
    if (position < document.size() && document[position] == ']') {
      ++position;
      break;
    }

    ExpectCharacter(document, position, '[', "at waypoint start");
    const float64 x = ParseNumber(document, position);
    ExpectCharacter(document, position, ',', "between waypoint coordinates");
    const Point2D point{x, ParseNumber(document, position)};
    ExpectCharacter(document, position, ']', "at waypoint end");
    if (route.empty() ||
      SquaredDistance(route.back(), point) > kDuplicatePointDistanceSquared)
    {
      route.push_back(point);
    }

    SkipWhitespace(document, position);
    if (position < document.size() && document[position] == ',') {
      ++position;
      continue;
    }
    if (position < document.size() && document[position] == ']') {
      ++position;
      break;
    }
    throw std::runtime_error("invalid route waypoints: expected ',' or array end");
  }

  if (route.size() >= 2U &&
    SquaredDistance(route.front(), route.back()) <= kDuplicatePointDistanceSquared)
  {
    route.pop_back();
  }
  if (route.size() < 2U) {
    throw std::runtime_error("route must contain at least two distinct waypoints");
  }
  return route;
}

GlobalPathResult BuildVehicleFrameGlobalPath(
  const std::vector<Point2D> & map_route,
  const VehiclePose2D & vehicle_pose,
  float64 horizon_m)
{
  GlobalPathResult result;
  if (map_route.size() < 2U || !IsFinite(vehicle_pose.x) || !IsFinite(vehicle_pose.y) ||
    !IsFinite(vehicle_pose.yaw_rad) || !IsFinite(horizon_m) || horizon_m <= 0.0)
  {
    return result;
  }
  for (const auto & point : map_route) {
    if (!IsFinitePoint(point)) {
      return result;
    }
  }

  const Point2D vehicle_map{vehicle_pose.x, vehicle_pose.y};
  const RouteProjection projection = FindClosestClosedRouteProjection(map_route, vehicle_map);
  if (!projection.valid) {
    return result;
  }

  std::vector<Point2D> map_path{projection.point};
  Point2D segment_start = projection.point;
  std::size_t next_index = (projection.segment_index + 1U) % map_route.size();
  float64 remaining_distance = horizon_m;

  for (std::size_t traversed_segments = 0U;
    traversed_segments <= map_route.size() && remaining_distance > 0.0;
    ++traversed_segments)
  {
    const Point2D segment_end = map_route[next_index];
    const float64 dx = segment_end.x - segment_start.x;
    const float64 dy = segment_end.y - segment_start.y;
    const float64 segment_length = Normalize2D(dx, dy);
    if (segment_length <= std::sqrt(kDuplicatePointDistanceSquared)) {
      segment_start = segment_end;
      next_index = (next_index + 1U) % map_route.size();
      continue;
    }

    if (remaining_distance < segment_length) {
      const float64 ratio = remaining_distance / segment_length;
      map_path.push_back(Point2D{
        segment_start.x + ratio * dx,
        segment_start.y + ratio * dy});
      remaining_distance = 0.0;
      break;
    }

    map_path.push_back(segment_end);
    remaining_distance -= segment_length;
    segment_start = segment_end;
    next_index = (next_index + 1U) % map_route.size();
  }

  for (const auto & map_point : map_path) {
    const Point2D vehicle_point = MapToVehicle(map_point, vehicle_pose);
    if (result.path.empty() ||
      SquaredDistance(result.path.back(), vehicle_point) > kDuplicatePointDistanceSquared)
    {
      result.path.push_back(vehicle_point);
    }
  }
  if (result.path.size() < 2U) {
    result.path.clear();
    return result;
  }

  const float64 heading_x = result.path[1].x - result.path[0].x;
  const float64 heading_y = result.path[1].y - result.path[0].y;
  result.valid = true;
  result.route_segment_index = projection.segment_index;
  result.distance_to_route_m = std::sqrt(projection.distance_squared);
  result.heading_rad = std::atan2(heading_y, heading_x);
  return result;
}

PathCorner DetectUpcomingCorner(
  const std::vector<Point2D> & path,
  float64 curvature_threshold_per_m,
  float64 minimum_heading_change_rad)
{
  PathCorner result;
  if (path.size() < 3U || !IsFinite(curvature_threshold_per_m) ||
    curvature_threshold_per_m <= 0.0 || !IsFinite(minimum_heading_change_rad) ||
    minimum_heading_change_rad < 0.0)
  {
    return result;
  }

  float64 distance_to_vertex = 0.0;
  for (std::size_t index = 1U; index + 1U < path.size(); ++index) {
    const float64 first_dx = path[index].x - path[index - 1U].x;
    const float64 first_dy = path[index].y - path[index - 1U].y;
    const float64 second_dx = path[index + 1U].x - path[index].x;
    const float64 second_dy = path[index + 1U].y - path[index].y;
    const float64 first_length = Normalize2D(first_dx, first_dy);
    const float64 second_length = Normalize2D(second_dx, second_dy);
    distance_to_vertex += first_length;
    if (first_length <= std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED) ||
      second_length <= std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED))
    {
      continue;
    }

    const float64 heading_change = std::abs(std::atan2(
      first_dx * second_dy - first_dy * second_dx,
      first_dx * second_dx + first_dy * second_dy));
    const float64 curvature = heading_change / (0.5 * (first_length + second_length));
    if (heading_change >= minimum_heading_change_rad &&
      curvature >= curvature_threshold_per_m)
    {
      result.detected = true;
      result.distance_m = distance_to_vertex;
      result.curvature_per_m = curvature;
      return result;
    }
  }
  return result;
}

DrivingModeSelection SelectDrivingMode(
  const std::vector<Point2D> & path,
  bool obstacle_detected,
  float64 preview_distance_m,
  float64 s_curve_min_heading_change_rad,
  float64 corner_min_heading_change_rad,
  float64 s_curve_reentry_heading_change_rad)
{
  DrivingModeSelection result;
  if (obstacle_detected) {
    result.mode = DrivingMode::kObstacle;
    return result;
  }
  if (path.size() < 2U || !IsFinite(preview_distance_m) || preview_distance_m <= 0.0 ||
    !IsFinite(s_curve_min_heading_change_rad) || s_curve_min_heading_change_rad < 0.0 ||
    !IsFinite(corner_min_heading_change_rad) ||
    corner_min_heading_change_rad <= s_curve_min_heading_change_rad ||
    !IsFinite(s_curve_reentry_heading_change_rad) ||
    s_curve_reentry_heading_change_rad <= corner_min_heading_change_rad ||
    s_curve_reentry_heading_change_rad > c_PI)
  {
    return result;
  }

  const PathProjection projection = FindClosestPathProjection(path, 0.0);
  if (!projection.valid) return result;

  const float64 initial_heading = std::atan2(projection.tangent_y, projection.tangent_x);
  float64 remaining_distance = preview_distance_m;
  Point2D segment_start{projection.x, projection.y};
  for (std::size_t index = projection.segment_index;
    index + 1U < path.size() && remaining_distance > 0.0; ++index)
  {
    const Point2D segment_end = path[index + 1U];
    const float64 dx = segment_end.x - segment_start.x;
    const float64 dy = segment_end.y - segment_start.y;
    const float64 length = Normalize2D(dx, dy);
    if (length > std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED)) {
      const float64 heading = std::atan2(dy, dx);
      const float64 signed_heading_change = NormalizeAngle(heading - initial_heading);
      const float64 absolute_heading_change = std::abs(signed_heading_change);
      if (absolute_heading_change > result.maximum_heading_change_rad) {
        result.maximum_heading_change_rad = absolute_heading_change;
        result.signed_maximum_heading_change_rad = signed_heading_change;
      }
      remaining_distance -= std::min(remaining_distance, length);
    }
    segment_start = segment_end;
  }

  if (result.maximum_heading_change_rad >= s_curve_reentry_heading_change_rad) {
    result.mode = DrivingMode::kSCurve;
  } else if (result.maximum_heading_change_rad >= corner_min_heading_change_rad) {
    // base_link에서 음의 헤딩 변화는 우회전이므로 S-curve 파라미터를 사용한다.
    result.mode = result.signed_maximum_heading_change_rad < 0.0 ?
      DrivingMode::kSCurve : DrivingMode::kCorner;
  } else if (result.maximum_heading_change_rad >= s_curve_min_heading_change_rad) {
    result.mode = DrivingMode::kSCurve;
  }
  return result;
}

PathProjection FindClosestPathProjection(
  const std::vector<Point2D> & path, float64 control_point_x)
{
  PathProjection closest;
  float64 closest_distance_squared = std::numeric_limits<float64>::infinity();

  for (std::size_t index = 0; index + 1 < path.size(); ++index) {
    const auto & first = path[index];
    const auto & second = path[index + 1];
    const float64 dx = second.x - first.x;
    const float64 dy = second.y - first.y;
    const float64 length_squared = dx * dx + dy * dy;
    if (length_squared <= c_MIN_SEGMENT_LENGTH_SQUARED ||
      std::max(first.x, second.x) <= control_point_x)
    {
      continue;
    }

    const float64 projection_ratio = ClampValue(
      ((control_point_x - first.x) * dx - first.y * dy) / length_squared,
      0.0, 1.0);
    const float64 projection_x = first.x + projection_ratio * dx;
    const float64 projection_y = first.y + projection_ratio * dy;
    const float64 error_x = projection_x - control_point_x;
    const float64 distance_squared = error_x * error_x + projection_y * projection_y;

    if (distance_squared < closest_distance_squared) {
      const float64 length = std::sqrt(length_squared);
      closest_distance_squared = distance_squared;
      closest.valid = true;
      closest.x = projection_x;
      closest.y = projection_y;
      closest.tangent_x = dx / length;
      closest.tangent_y = dy / length;
      closest.segment_index = index;
    }
  }
  return closest;
}

PathTarget FindLookaheadPathTarget(
  const std::vector<Point2D> & path,
  const PathProjection & projection,
  float64 lookahead_distance_m)
{
  PathTarget target;
  if (!projection.valid || !IsFinite(lookahead_distance_m) || lookahead_distance_m < 0.0 ||
    path.size() < 2 || projection.segment_index + 1 >= path.size())
  {
    return target;
  }

  float64 remaining_distance = lookahead_distance_m;
  Point2D segment_start{projection.x, projection.y};
  float64 last_tangent_x = projection.tangent_x;
  float64 last_tangent_y = projection.tangent_y;

  for (std::size_t index = projection.segment_index; index + 1 < path.size(); ++index) {
    const Point2D segment_end = path[index + 1];
    const float64 dx = segment_end.x - segment_start.x;
    const float64 dy = segment_end.y - segment_start.y;
    const float64 segment_length = Normalize2D(dx, dy);

    if (segment_length <= std::sqrt(c_MIN_SEGMENT_LENGTH_SQUARED)) {
      segment_start = segment_end;
      continue;
    }

    last_tangent_x = dx / segment_length;
    last_tangent_y = dy / segment_length;
    if (remaining_distance < segment_length) {
      const float64 ratio = remaining_distance / segment_length;
      target.valid = true;
      target.point.x = segment_start.x + ratio * dx;
      target.point.y = segment_start.y + ratio * dy;
      target.tangent_x = last_tangent_x;
      target.tangent_y = last_tangent_y;
      return target;
    }

    remaining_distance -= segment_length;
    segment_start = segment_end;
  }

  target.valid = true;
  target.point = path.back();
  target.tangent_x = last_tangent_x;
  target.tangent_y = last_tangent_y;
  return target;
}

float64 DynamicLookaheadDistance(
  float64 speed_mps,
  float64 minimum_lookahead_m,
  float64 maximum_lookahead_m,
  float64 speed_gain_sec)
{
  if (!IsFinite(speed_mps) || !IsFinite(minimum_lookahead_m) ||
    !IsFinite(maximum_lookahead_m) || !IsFinite(speed_gain_sec) ||
    minimum_lookahead_m <= 0.0 || maximum_lookahead_m < minimum_lookahead_m ||
    speed_gain_sec < 0.0)
  {
    throw std::invalid_argument("invalid dynamic lookahead input");
  }

  return ClampValue(
    minimum_lookahead_m + std::abs(speed_mps) * speed_gain_sec,
    minimum_lookahead_m,
    maximum_lookahead_m);
}

float64 InterpolateStanleyGain(
  float64 speed_mps, float64 minimum_speed_mps, float64 maximum_speed_mps,
  float64 low_speed_gain, float64 high_speed_gain)
{
  if (!IsFinite(speed_mps) || !IsFinite(minimum_speed_mps) ||
    !IsFinite(maximum_speed_mps) || !IsFinite(low_speed_gain) ||
    !IsFinite(high_speed_gain) || maximum_speed_mps <= minimum_speed_mps)
  {
    throw std::invalid_argument("invalid Stanley gain interpolation input");
  }
  const float64 ratio = ClampValue(
    (std::abs(speed_mps) - minimum_speed_mps) /
    (maximum_speed_mps - minimum_speed_mps), 0.0, 1.0);
  return low_speed_gain + ratio * (high_speed_gain - low_speed_gain);
}

float64 BicycleYawRate(
  float64 linear_velocity_mps,
  float64 steering_angle_rad,
  float64 wheelbase_m)
{
  if (!IsFinite(linear_velocity_mps) || !IsFinite(steering_angle_rad) ||
    !IsFinite(wheelbase_m) || wheelbase_m <= 0.0)
  {
    throw std::invalid_argument("invalid bicycle model input");
  }
  return linear_velocity_mps / wheelbase_m * std::tan(steering_angle_rad);
}

std::string_view PlanningStatusMessage(PlanningStatus status) noexcept
{
  switch (status) {
    case PlanningStatus::kPlanned:
      return "planned";
    case PlanningStatus::kInvalidReference:
      return "invalid reference path";
    case PlanningStatus::kNoSafePath:
      return "no collision-free path";
  }
  return "unknown planning status";
}

std::string_view ControlStatusMessage(ControlStatus status) noexcept
{
  switch (status) {
    case ControlStatus::kTracking:
      return "tracking";
    case ControlStatus::kInvalidLane:
      return "invalid lane result";
    case ControlStatus::kLowConfidence:
      return "low lane confidence";
    case ControlStatus::kInvalidPath:
      return "invalid lane path";
    case ControlStatus::kInvalidCorner:
      return "invalid corner metadata";
    case ControlStatus::kInvalidInput:
      return "invalid control input";
  }
  return "unknown control status";
}

std::string_view DrivingModeName(DrivingMode mode) noexcept
{
  switch (mode) {
    case DrivingMode::kStraight:
      return "straight";
    case DrivingMode::kSCurve:
      return "s_curve";
    case DrivingMode::kCorner:
      return "corner";
    case DrivingMode::kObstacle:
      return "obstacle";
  }
  return "unknown";
}
