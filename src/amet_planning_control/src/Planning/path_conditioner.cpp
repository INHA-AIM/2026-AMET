#include "Planning/path_conditioner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "Planning/planning.hpp"

namespace
{
constexpr float64 kMinimumPointSpacingM = 0.01;
constexpr std::size_t kDenseBezierSamples = 101U;
constexpr float64 kIntersectionTolerance = 1.0e-9;

float64 Distance(const Point2D & first, const Point2D & second) noexcept
{
  return std::hypot(second.x - first.x, second.y - first.y);
}

std::vector<Point2D> SanitizePath(const std::vector<Point2D> & input)
{
  std::vector<Point2D> clean;
  clean.reserve(input.size());
  for (const auto & point : input) {
    if (!IsFinite(point.x) || !IsFinite(point.y) || point.x < -0.05) {continue;}
    if (!clean.empty() && Distance(clean.back(), point) < kMinimumPointSpacingM) {continue;}
    clean.push_back(point);
  }
  return clean;
}

Point2D CubicBezier(
  const Point2D & p0, const Point2D & p1, const Point2D & p2,
  const Point2D & p3, float64 t) noexcept
{
  const float64 u = 1.0 - t;
  const float64 b0 = u * u * u;
  const float64 b1 = 3.0 * u * u * t;
  const float64 b2 = 3.0 * u * t * t;
  const float64 b3 = t * t * t;
  return {
    b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
    b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y};
}

float64 MaximumBezierCurvature(
  const Point2D & p0, const Point2D & p1,
  const Point2D & p2, const Point2D & p3) noexcept
{
  float64 maximum = 0.0;
  // 21개 출력점만 검사하면 그 사이의 곡률 peak를 놓칠 수 있다. cubic의
  // 도함수를 41개 위치에서 직접 계산해 출력 해상도와 무관하게 제한한다.
  for (std::size_t index = 0U; index <= 40U; ++index) {
    const float64 t = static_cast<float64>(index) / 40.0;
    const float64 u = 1.0 - t;
    const float64 dx = 3.0 * u * u * (p1.x - p0.x) +
      6.0 * u * t * (p2.x - p1.x) + 3.0 * t * t * (p3.x - p2.x);
    const float64 dy = 3.0 * u * u * (p1.y - p0.y) +
      6.0 * u * t * (p2.y - p1.y) + 3.0 * t * t * (p3.y - p2.y);
    const float64 ddx = 6.0 * u * (p2.x - 2.0 * p1.x + p0.x) +
      6.0 * t * (p3.x - 2.0 * p2.x + p1.x);
    const float64 ddy = 6.0 * u * (p2.y - 2.0 * p1.y + p0.y) +
      6.0 * t * (p3.y - 2.0 * p2.y + p1.y);
    const float64 speed_squared = dx * dx + dy * dy;
    if (speed_squared <= 1.0e-12) {
      return std::numeric_limits<float64>::infinity();
    }
    maximum = std::max(maximum,
      std::abs(dx * ddy - dy * ddx) / std::pow(speed_squared, 1.5));
  }
  return maximum;
}

bool FitBezierControlPoint(
  const std::vector<Point2D> & observations, const Point2D & p0,
  const Point2D & p1, const Point2D & p3, Point2D & p2)
{
  std::vector<float64> cumulative(observations.size(), 0.0);
  float64 total = Distance(p0, observations.front());
  cumulative.front() = total;
  for (std::size_t index = 1U; index < observations.size(); ++index) {
    total += Distance(observations[index - 1U], observations[index]);
    cumulative[index] = total;
  }
  if (total < 1.0e-6) {return false;}

  float64 denominator = 0.0;
  float64 numerator_x = 0.0;
  float64 numerator_y = 0.0;
  for (std::size_t index = 0U; index + 1U < observations.size(); ++index) {
    const float64 t = std::clamp(cumulative[index] / total, 0.0, 1.0);
    const float64 u = 1.0 - t;
    const float64 b0 = u * u * u;
    const float64 b1 = 3.0 * u * u * t;
    const float64 b2 = 3.0 * u * t * t;
    const float64 b3 = t * t * t;
    const float64 weight = 0.5 + t * t;  // 먼 점을 조금 더 믿어 코너 방향을 보존한다.
    if (std::abs(b2) < 1.0e-8) {continue;}
    numerator_x += weight * b2 *
      (observations[index].x - b0 * p0.x - b1 * p1.x - b3 * p3.x);
    numerator_y += weight * b2 *
      (observations[index].y - b0 * p0.y - b1 * p1.y - b3 * p3.y);
    denominator += weight * b2 * b2;
  }
  if (denominator < 1.0e-8) {return false;}
  p2 = {numerator_x / denominator, numerator_y / denominator};
  return IsFinite(p2.x) && IsFinite(p2.y);
}

std::vector<Point2D> SampleBezierByArcLength(
  const Point2D & p0, const Point2D & p1, const Point2D & p2,
  const Point2D & p3, std::size_t output_count)
{
  std::array<Point2D, kDenseBezierSamples> dense{};
  std::array<float64, kDenseBezierSamples> arc{};
  dense[0] = p0;
  for (std::size_t index = 1U; index < kDenseBezierSamples; ++index) {
    const float64 t = static_cast<float64>(index) /
      static_cast<float64>(kDenseBezierSamples - 1U);
    dense[index] = CubicBezier(p0, p1, p2, p3, t);
    arc[index] = arc[index - 1U] + Distance(dense[index - 1U], dense[index]);
  }
  if (arc.back() < 1.0e-6) {return {};}

  std::vector<Point2D> output;
  output.reserve(output_count);
  std::size_t upper = 1U;
  for (std::size_t sample = 0U; sample < output_count; ++sample) {
    const float64 wanted = arc.back() * static_cast<float64>(sample) /
      static_cast<float64>(output_count - 1U);
    while (upper + 1U < kDenseBezierSamples && arc[upper] < wanted) {++upper;}
    const std::size_t lower = upper - 1U;
    const float64 span = arc[upper] - arc[lower];
    const float64 ratio = span > 1.0e-9 ? (wanted - arc[lower]) / span : 0.0;
    output.push_back({
      dense[lower].x + ratio * (dense[upper].x - dense[lower].x),
      dense[lower].y + ratio * (dense[upper].y - dense[lower].y)});
  }
  return output;
}

float64 ObservationError(
  const std::vector<Point2D> & observations,
  const std::vector<Point2D> & sampled) noexcept
{
  float64 error = 0.0;
  for (const auto & observation : observations) {
    float64 nearest_squared = std::numeric_limits<float64>::infinity();
    for (const auto & point : sampled) {
      const float64 dx = point.x - observation.x;
      const float64 dy = point.y - observation.y;
      nearest_squared = std::min(nearest_squared, dx * dx + dy * dy);
    }
    error += nearest_squared;
  }
  return error;
}

float64 Orientation(const Point2D & a, const Point2D & b, const Point2D & c) noexcept
{
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

bool ProperlyIntersects(
  const Point2D & a, const Point2D & b, const Point2D & c, const Point2D & d) noexcept
{
  const float64 ab_c = Orientation(a, b, c);
  const float64 ab_d = Orientation(a, b, d);
  const float64 cd_a = Orientation(c, d, a);
  const float64 cd_b = Orientation(c, d, b);
  return ((ab_c > kIntersectionTolerance && ab_d < -kIntersectionTolerance) ||
         (ab_c < -kIntersectionTolerance && ab_d > kIntersectionTolerance)) &&
         ((cd_a > kIntersectionTolerance && cd_b < -kIntersectionTolerance) ||
         (cd_a < -kIntersectionTolerance && cd_b > kIntersectionTolerance));
}

}  // namespace

void ValidatePathConditionerParameters(const PathConditionerParameters & parameters)
{
  if (parameters.output_point_count < 3U || parameters.minimum_input_point_count < 3U ||
    !IsFinite(parameters.anchor_distance_m) || parameters.anchor_distance_m <= 0.0 ||
    !IsFinite(parameters.minimum_horizon_m) || parameters.minimum_horizon_m <= 0.0 ||
    !IsFinite(parameters.maximum_curvature_m_inv) || parameters.maximum_curvature_m_inv <= 0.0)
  {
    throw std::invalid_argument("invalid path conditioner parameters");
  }
}

float64 MaximumDiscreteCurvature(const std::vector<Point2D> & path) noexcept
{
  float64 maximum = 0.0;
  for (std::size_t index = 1U; index + 1U < path.size(); ++index) {
    const Point2D & a = path[index - 1U];
    const Point2D & b = path[index];
    const Point2D & c = path[index + 1U];
    const float64 ab = Distance(a, b);
    const float64 bc = Distance(b, c);
    const float64 ac = Distance(a, c);
    const float64 denominator = ab * bc * ac;
    if (denominator <= 1.0e-12) {continue;}
    const float64 cross = std::abs(
      (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x));
    maximum = std::max(maximum, 2.0 * cross / denominator);
  }
  return maximum;
}

bool PathSelfIntersects(const std::vector<Point2D> & path) noexcept
{
  for (std::size_t first = 0U; first + 1U < path.size(); ++first) {
    for (std::size_t second = first + 2U; second + 1U < path.size(); ++second) {
      if (ProperlyIntersects(path[first], path[first + 1U],
          path[second], path[second + 1U]))
      {
        return true;
      }
    }
  }
  return false;
}

PlanningLane ConditionPath(
  const PlanningLane & input, const PlanningLane & left_boundary,
  const PlanningLane & right_boundary, const PlanningParameters & planning_parameters,
  const PathConditionerParameters & parameters, PathConditionReport & report)
{
  report = PathConditionReport{};
  report.input_point_count = input.path.size();
  if (!parameters.enable) {
    report.status = PathConditionStatus::kDisabled;
    report.used_input_point_count = input.path.size();
    report.output_point_count = input.path.size();
    report.maximum_curvature_m_inv = MaximumDiscreteCurvature(input.path);
    return input;
  }
  if (!IsUsableReferenceLane(input)) {
    report.status = PathConditionStatus::kInvalidInput;
    return PlanningLane{};
  }

  std::vector<Point2D> clean = SanitizePath(input.path);
  if (clean.size() < parameters.minimum_input_point_count) {
    report.status = PathConditionStatus::kInvalidInput;
    return PlanningLane{};
  }

  PathConditionStatus last_failure = PathConditionStatus::kInvalidInput;
  for (std::size_t used = clean.size(); used >= parameters.minimum_input_point_count; --used) {
    const Point2D p0{0.0, 0.0};
    const Point2D p3 = clean[used - 1U];
    if (Distance(p0, p3) < parameters.minimum_horizon_m) {
      last_failure = PathConditionStatus::kTooShort;
      continue;
    }
    const float64 anchor = std::min(parameters.anchor_distance_m,
      std::max(0.05, 0.40 * Distance(p0, p3)));
    const Point2D p1{anchor, 0.0};
    Point2D fitted_p2;
    const std::vector<Point2D> observations(clean.begin(), clean.begin() + used);
    if (!FitBezierControlPoint(observations, p0, p1, p3, fitted_p2)) {
      last_failure = PathConditionStatus::kInvalidInput;
      continue;
    }

    // 무제약 최소제곱 P2는 실제 bag의 직각 노란선 앞 작은 반대방향 흔들림까지
    // 따라 S자로 꺾인다. 먼저 그 해를 시험하고, 물리 한계를 넘으면 P3 현의
    // 접선/법선 좌표에서 작은 5x5 탐색으로 가장 가까운 feasible P2를 찾는다.
    // 25*101*3점은 실차에서 grid 재생성보다 훨씬 작고 heap 크기도 고정적이다.
    std::vector<Point2D> p2_candidates;
    p2_candidates.reserve(26U);
    p2_candidates.push_back(fitted_p2);
    const float64 chord_length = Distance(p0, p3);
    const float64 chord_x = p3.x / chord_length;
    const float64 chord_y = p3.y / chord_length;
    for (const float64 along : {0.30, 0.40, 0.50, 0.60, 0.70}) {
      for (const float64 across : {-0.25, -0.125, 0.0, 0.125, 0.25}) {
        p2_candidates.push_back({
          p1.x + chord_length * (along * chord_x - across * chord_y),
          p1.y + chord_length * (along * chord_y + across * chord_x)});
      }
    }

    PlanningLane best_output;
    float64 best_error = std::numeric_limits<float64>::infinity();
    float64 best_curvature = 0.0;
    bool saw_curvature_failure = false;
    bool saw_intersection = false;
    bool saw_envelope_failure = false;
    for (const Point2D & p2 : p2_candidates) {
      std::vector<Point2D> conditioned = SampleBezierByArcLength(
        p0, p1, p2, p3, parameters.output_point_count);
      if (conditioned.size() != parameters.output_point_count) {continue;}
      if (PathSelfIntersects(conditioned)) {
        saw_intersection = true;
        continue;
      }
      const float64 maximum_curvature = MaximumBezierCurvature(p0, p1, p2, p3);
      if (maximum_curvature > parameters.maximum_curvature_m_inv + 1.0e-6) {
        saw_curvature_failure = true;
        continue;
      }
      PlanningLane candidate = input;
      candidate.path = conditioned;
      candidate.valid = true;
      candidate.heading_rad = std::atan2(
        candidate.path[1].y - candidate.path[0].y,
        candidate.path[1].x - candidate.path[0].x);
      if (!IsTrackPathInsideEnvelope(
          candidate, left_boundary, right_boundary, planning_parameters))
      {
        saw_envelope_failure = true;
        continue;
      }
      const float64 error = ObservationError(observations, conditioned);
      if (error < best_error) {
        best_error = error;
        best_output = std::move(candidate);
        best_curvature = maximum_curvature;
      }
    }
    if (best_output.valid) {
      report.status = PathConditionStatus::kConditioned;
      report.used_input_point_count = used;
      report.output_point_count = best_output.path.size();
      report.maximum_curvature_m_inv = best_curvature;
      return best_output;
    }
    if (saw_envelope_failure) {
      last_failure = PathConditionStatus::kOutsideEnvelope;
    } else if (saw_curvature_failure) {
      last_failure = PathConditionStatus::kCurvatureExceeded;
    } else if (saw_intersection) {
      last_failure = PathConditionStatus::kSelfIntersection;
    }
  }

  report.status = last_failure;
  return PlanningLane{};
}

PerceivedTrackGeometry ConditionTrackPaths(
  const PerceivedTrackGeometry & input, const PlanningParameters & planning_parameters,
  const PathConditionerParameters & parameters, TrackConditionReport & report)
{
  report = TrackConditionReport{};
  PerceivedTrackGeometry output = input;
  auto condition = [&](const PlanningLane & source, PlanningLane & target,
      PathConditionReport & lane_report)
    {
      target = ConditionPath(source, input.left_track_boundary,
          input.right_track_boundary, planning_parameters, parameters, lane_report);
      if (lane_report.valid()) {
        ++report.conditioned_count;
      } else if (source.valid) {
        ++report.rejected_count;
      }
    };
  condition(input.track_center, output.track_center, report.track_center);
  condition(input.left_lane_center, output.left_lane_center, report.left_lane_center);
  condition(input.right_lane_center, output.right_lane_center, report.right_lane_center);
  return output;
}

const char * PathConditionStatusName(PathConditionStatus status) noexcept
{
  switch (status) {
    case PathConditionStatus::kDisabled: return "disabled";
    case PathConditionStatus::kConditioned: return "conditioned";
    case PathConditionStatus::kInvalidInput: return "invalid-input";
    case PathConditionStatus::kTooShort: return "too-short";
    case PathConditionStatus::kCurvatureExceeded: return "curvature-exceeded";
    case PathConditionStatus::kSelfIntersection: return "self-intersection";
    case PathConditionStatus::kOutsideEnvelope: return "outside-envelope";
  }
  return "unknown";
}
