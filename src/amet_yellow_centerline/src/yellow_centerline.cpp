#include "amet_yellow_centerline/yellow_centerline.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace amet_yellow_centerline
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1.0e-8;

double point_distance(const MetricPoint & first, const MetricPoint & second)
{
  return std::hypot(first.x - second.x, first.y - second.y);
}

LineModel line_from_two_points(const MetricPoint & first, const MetricPoint & second)
{
  const double dx = second.x - first.x;
  const double dy = second.y - first.y;
  const double length = std::hypot(dx, dy);
  if (length < kEpsilon) {
    return {};
  }
  return {
    dy / length,
    -dx / length,
    0.0,
    true,
  };
}

LineModel completed_line_from_two_points(
  const MetricPoint & first, const MetricPoint & second)
{
  LineModel line = line_from_two_points(first, second);
  if (line.valid) {
    line.c = -(line.a * first.x + line.b * first.y);
  }
  return line;
}

double point_line_distance(const MetricPoint & point, const LineModel & line)
{
  return std::abs(line.a * point.x + line.b * point.y + line.c);
}

std::pair<double, double> line_direction(const LineModel & line)
{
  const double norm = std::hypot(line.a, line.b);
  if (norm < kEpsilon) {
    return {0.0, 0.0};
  }
  return {-line.b / norm, line.a / norm};
}

double line_angle_deg(const LineModel & first, const LineModel & second)
{
  const auto first_direction = line_direction(first);
  const auto second_direction = line_direction(second);
  const double dot = std::clamp(
    std::abs(
      first_direction.first * second_direction.first +
      first_direction.second * second_direction.second),
    0.0, 1.0);
  return std::acos(dot) * 180.0 / kPi;
}

std::optional<MetricPoint> line_intersection(
  const LineModel & first, const LineModel & second)
{
  const double determinant = first.a * second.b - second.a * first.b;
  if (std::abs(determinant) < kEpsilon) {
    return std::nullopt;
  }
  return MetricPoint{
    (first.b * second.c - second.b * first.c) / determinant,
    (first.c * second.a - second.c * first.a) / determinant,
  };
}

MetricPoint project_point_to_line(const MetricPoint & point, const LineModel & line)
{
  const double signed_distance = line.a * point.x + line.b * point.y + line.c;
  return {
    point.x - signed_distance * line.a,
    point.y - signed_distance * line.b,
  };
}

LineModel refine_line(const std::vector<MetricPoint> & points)
{
  if (points.size() < 2U) {
    return {};
  }
  std::vector<cv::Point2f> fit_points;
  fit_points.reserve(points.size());
  for (const MetricPoint & point : points) {
    fit_points.emplace_back(
      static_cast<float>(point.x), static_cast<float>(point.y));
  }

  cv::Vec4f fitted;
  cv::fitLine(fit_points, fitted, cv::DIST_L2, 0.0, 0.01, 0.01);
  double a = -static_cast<double>(fitted[1]);
  double b = static_cast<double>(fitted[0]);
  const double norm = std::hypot(a, b);
  if (norm < kEpsilon) {
    return {};
  }
  a /= norm;
  b /= norm;
  return {
    a,
    b,
    -(a * static_cast<double>(fitted[2]) + b * static_cast<double>(fitted[3])),
    true,
  };
}

std::vector<MetricPoint> get_inlier_points(
  const std::vector<MetricPoint> & points,
  const LineModel & line,
  double threshold)
{
  std::vector<MetricPoint> inliers;
  if (!line.valid) {
    return inliers;
  }
  inliers.reserve(points.size());
  for (const MetricPoint & point : points) {
    if (point_line_distance(point, line) < threshold) {
      inliers.push_back(point);
    }
  }
  return inliers;
}

double point_set_span(const std::vector<MetricPoint> & points, const LineModel & line)
{
  if (points.size() < 2U) {
    return 0.0;
  }
  if (line.valid) {
    const auto direction = line_direction(line);
    double minimum = std::numeric_limits<double>::infinity();
    double maximum = -std::numeric_limits<double>::infinity();
    for (const MetricPoint & point : points) {
      const double projected =
        point.x * direction.first + point.y * direction.second;
      minimum = std::min(minimum, projected);
      maximum = std::max(maximum, projected);
    }
    return maximum - minimum;
  }

  double maximum = 0.0;
  for (std::size_t first = 0; first < points.size(); ++first) {
    for (std::size_t second = first + 1U; second < points.size(); ++second) {
      maximum = std::max(maximum, point_distance(points[first], points[second]));
    }
  }
  return maximum;
}

std::optional<MetricPoint> nearest_projected_point(
  const std::vector<MetricPoint> & points, const LineModel & line)
{
  std::optional<MetricPoint> best;
  double best_distance = std::numeric_limits<double>::infinity();
  for (const MetricPoint & point : points) {
    const MetricPoint projected = project_point_to_line(point, line);
    const double distance = std::hypot(projected.x, projected.y);
    if (distance < best_distance) {
      best_distance = distance;
      best = projected;
    }
  }
  return best;
}

std::optional<MetricPoint> farthest_projected_point(
  const std::vector<MetricPoint> & points,
  const LineModel & line,
  const MetricPoint & reference)
{
  std::optional<MetricPoint> best;
  double best_distance = -1.0;
  for (const MetricPoint & point : points) {
    const MetricPoint projected = project_point_to_line(point, line);
    const double distance = point_distance(projected, reference);
    if (distance > best_distance) {
      best_distance = distance;
      best = projected;
    }
  }
  return best;
}

std::pair<std::optional<MetricPoint>, std::optional<MetricPoint>> line_endpoints(
  const LineModel & line, const std::vector<MetricPoint> & points)
{
  if (!line.valid || points.empty()) {
    return {std::nullopt, std::nullopt};
  }
  const std::optional<MetricPoint> start = nearest_projected_point(points, line);
  if (!start.has_value()) {
    return {std::nullopt, std::nullopt};
  }
  return {start, farthest_projected_point(points, line, *start)};
}

double nearest_point_distance(
  const MetricPoint & reference, const std::vector<MetricPoint> & points)
{
  double nearest = std::numeric_limits<double>::infinity();
  for (const MetricPoint & point : points) {
    nearest = std::min(nearest, point_distance(reference, point));
  }
  return nearest;
}

void append_segment(
  std::vector<MetricPoint> & path,
  const MetricPoint & start,
  const MetricPoint & end,
  double step_m,
  bool include_start)
{
  const double length = point_distance(start, end);
  if (length < kEpsilon) {
    return;
  }
  const int steps = std::max(1, static_cast<int>(std::ceil(length / step_m)));
  path.reserve(path.size() + static_cast<std::size_t>(steps + 1));
  for (int index = 0; index <= steps; ++index) {
    if (!include_start && index == 0) {
      continue;
    }
    const double ratio = static_cast<double>(index) / static_cast<double>(steps);
    path.push_back({
      start.x + ratio * (end.x - start.x),
      start.y + ratio * (end.y - start.y),
    });
  }
}

double normalize_angle(double angle)
{
  while (angle >= kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

}  // namespace

YellowCenterline::YellowCenterline(YellowCenterlineConfig config)
: config_(std::move(config))
{
  if (config_.image_width <= 0 || config_.image_height <= 0) {
    throw std::invalid_argument("image dimensions must be positive");
  }
  if (config_.roi_y_start < 0 || config_.roi_y_start >= config_.image_height) {
    throw std::invalid_argument("ROI must be inside the image");
  }
  if (config_.camera_z_m <= 0.0 || config_.path_step_m <= 0.0) {
    throw std::invalid_argument("camera height and path step must be positive");
  }
  if (config_.x_max_m <= config_.x_min_m || config_.y_max_m <= config_.y_min_m) {
    throw std::invalid_argument("metric bounds are invalid");
  }

  fx_ = static_cast<double>(config_.image_width) /
    (2.0 * std::tan(config_.horizontal_fov_rad / 2.0));
  fy_ = fx_;
  cx_ = static_cast<double>(config_.image_width) / 2.0;
  cy_ = static_cast<double>(config_.image_height) / 2.0;
  const double pitch = config_.camera_pitch_down_deg * kPi / 180.0;
  pitch_sin_ = std::sin(pitch);
  pitch_cos_ = std::cos(pitch);
}

cv::Mat YellowCenterline::make_hsv_roi(const cv::Mat & frame) const
{
  const cv::Rect roi(
    0, config_.roi_y_start, config_.image_width,
    config_.image_height - config_.roi_y_start);
  cv::cvtColor(frame(roi), hsv_roi_buffer_, cv::COLOR_BGR2HSV);
  return hsv_roi_buffer_;
}

std::optional<MetricPoint> YellowCenterline::pixel_to_ground(double u, double v) const
{
  const double normalized_x = (u - cx_) / fx_;
  const double normalized_y = (v - cy_) / fy_;
  const double ray_x = pitch_cos_ - pitch_sin_ * normalized_y;
  const double ray_y = -normalized_x;
  const double ray_z = -pitch_sin_ - pitch_cos_ * normalized_y;
  if (ray_z >= -kEpsilon) {
    return std::nullopt;
  }
  const double scale = -config_.camera_z_m / ray_z;
  if (scale <= 0.0) {
    return std::nullopt;
  }
  MetricPoint point{
    config_.camera_x_m + scale * ray_x,
    config_.camera_y_m + scale * ray_y,
  };
  if (point.x <= 0.0) {
    return std::nullopt;
  }
  return point;
}

std::optional<cv::Point2d> YellowCenterline::ground_to_pixel(double x, double y) const
{
  const double delta_x = x - config_.camera_x_m;
  const double delta_y = y - config_.camera_y_m;
  const double delta_z = -config_.camera_z_m;
  const double optical_x = -delta_y;
  const double optical_y = -pitch_sin_ * delta_x - pitch_cos_ * delta_z;
  const double optical_z = pitch_cos_ * delta_x - pitch_sin_ * delta_z;
  if (optical_z <= kEpsilon) {
    return std::nullopt;
  }
  return cv::Point2d(
    fx_ * optical_x / optical_z + cx_,
    fy_ * optical_y / optical_z + cy_);
}

std::pair<int, int> YellowCenterline::metric_x_range_to_image_rows(
  double metric_x_min, double metric_x_max) const
{
  std::vector<double> rows;
  rows.reserve(4U);
  for (const double x : {metric_x_min, metric_x_max}) {
    for (const double y : {config_.y_min_m, config_.y_max_m}) {
      const auto pixel = ground_to_pixel(x, y);
      if (pixel.has_value()) {
        rows.push_back(pixel->y);
      }
    }
  }
  if (rows.empty()) {
    return {config_.roi_y_start, config_.image_height};
  }
  const auto limits = std::minmax_element(rows.begin(), rows.end());
  const int start = std::max(
    config_.roi_y_start,
    static_cast<int>(std::floor(*limits.first)) - config_.second_mask_row_margin_px);
  const int end = std::min(
    config_.image_height,
    static_cast<int>(std::ceil(*limits.second)) +
    config_.second_mask_row_margin_px + 1);
  return {start, end};
}

std::vector<MetricPoint> YellowCenterline::extract_centroids(
  const cv::Mat & mask,
  int row_start,
  std::optional<double> metric_x_min,
  std::optional<double> metric_x_max) const
{
  const int count = cv::connectedComponentsWithStats(
    mask, labels_buffer_, stats_buffer_, centroids_buffer_, 8, CV_32S);
  std::vector<MetricPoint> detections;
  detections.reserve(count > 1 ? static_cast<std::size_t>(count - 1) : 0U);
  for (int label = 1; label < count; ++label) {
    const int area = stats_buffer_.at<int>(label, cv::CC_STAT_AREA);
    if (area < config_.min_component_area || area > config_.max_component_area) {
      continue;
    }
    const double u = centroids_buffer_.at<double>(label, 0);
    const double v = centroids_buffer_.at<double>(label, 1) + row_start;
    const auto metric = pixel_to_ground(u, v);
    if (!metric.has_value()) {
      continue;
    }
    if (
      metric->x < config_.x_min_m || metric->x > config_.x_max_m ||
      metric->y < config_.y_min_m || metric->y > config_.y_max_m)
    {
      continue;
    }
    if (metric_x_min.has_value() && metric->x < *metric_x_min) {
      continue;
    }
    if (metric_x_max.has_value() && metric->x > *metric_x_max) {
      continue;
    }
    detections.push_back(*metric);
  }
  std::sort(
    detections.begin(), detections.end(),
    [](const MetricPoint & first, const MetricPoint & second) {
      return first.x < second.x;
    });
  return detections;
}

std::vector<MetricPoint> YellowCenterline::extract_distant_centroids(
  const cv::Mat & hsv_roi,
  double metric_x_min,
  double metric_x_max) const
{
  const auto rows = metric_x_range_to_image_rows(metric_x_min, metric_x_max);
  if (rows.first >= rows.second) {
    return {};
  }
  const int local_start = rows.first - config_.roi_y_start;
  const int local_end = rows.second - config_.roi_y_start;
  cv::inRange(
    hsv_roi.rowRange(local_start, local_end),
    config_.distant_yellow_low,
    config_.distant_yellow_high,
    distant_mask_buffer_);
  return extract_centroids(
    distant_mask_buffer_, rows.first, metric_x_min, metric_x_max);
}

std::pair<LineModel, std::vector<MetricPoint>> YellowCenterline::fit_primary_line(
  const std::vector<MetricPoint> & points) const
{
  if (points.size() < static_cast<std::size_t>(config_.min_line_inliers)) {
    return {};
  }

  const double nearest_x = std::min_element(
    points.begin(), points.end(),
    [](const MetricPoint & first, const MetricPoint & second) {
      return first.x < second.x;
    })->x;
  const double start_x_max = std::min(
    config_.primary_seed_max_x_m,
    nearest_x + config_.primary_start_x_window_m);

  std::vector<MetricPoint> best_chain;
  best_chain.reserve(points.size());
  std::tuple<std::size_t, double, double> best_score{0U, 0.0, 0.0};
  for (std::size_t start_index = 0; start_index < points.size(); ++start_index) {
    if (points[start_index].x > start_x_max) {
      continue;
    }
    for (std::size_t second_index = 0; second_index < points.size(); ++second_index) {
      if (second_index == start_index) {
        continue;
      }
      const double dx = points[second_index].x - points[start_index].x;
      const double dy = points[second_index].y - points[start_index].y;
      const double gap = std::hypot(dx, dy);
      if (
        dx < config_.primary_min_point_advance_m ||
        gap > config_.primary_max_point_gap_m || gap < kEpsilon)
      {
        continue;
      }
      const double heading = std::abs(std::atan2(dy, dx) * 180.0 / kPi);
      if (heading > config_.primary_max_heading_deg) {
        continue;
      }

      const double direction_x = dx / gap;
      const double direction_y = dy / gap;
      std::vector<std::pair<double, std::size_t>> ordered;
      ordered.reserve(points.size());
      for (std::size_t index = 0; index < points.size(); ++index) {
        const double relative_x = points[index].x - points[start_index].x;
        const double relative_y = points[index].y - points[start_index].y;
        const double along = relative_x * direction_x + relative_y * direction_y;
        const double distance = std::abs(
          relative_x * direction_y - relative_y * direction_x);
        if (along >= -config_.line_distance_threshold_m &&
          distance < config_.line_distance_threshold_m)
        {
          ordered.emplace_back(along, index);
        }
      }
      std::sort(ordered.begin(), ordered.end());

      std::vector<MetricPoint> chain{points[start_index]};
      chain.reserve(ordered.size() + 1U);
      MetricPoint previous = points[start_index];
      double previous_along = 0.0;
      for (const auto & item : ordered) {
        if (item.second == start_index || item.first <= previous_along + 1.0e-6) {
          continue;
        }
        const MetricPoint & point = points[item.second];
        if (point_distance(previous, point) > config_.primary_max_point_gap_m) {
          break;
        }
        chain.push_back(point);
        previous = point;
        previous_along = item.first;
      }
      if (chain.size() < static_cast<std::size_t>(config_.min_line_inliers)) {
        continue;
      }
      const double span = point_distance(chain.front(), chain.back());
      if (span < config_.primary_min_span_m) {
        continue;
      }
      const auto score = std::make_tuple(chain.size(), span, -points[start_index].x);
      if (score > best_score) {
        best_score = score;
        best_chain = std::move(chain);
      }
    }
  }

  if (best_chain.size() < static_cast<std::size_t>(config_.min_line_inliers)) {
    return {};
  }
  const auto start_pixel = ground_to_pixel(best_chain.front().x, best_chain.front().y);
  if (!start_pixel.has_value() ||
    start_pixel->y <= config_.primary_start_reject_max_image_y_px)
  {
    return {};
  }
  const LineModel line = refine_line(best_chain);
  if (!line.valid) {
    return {};
  }
  return {line, get_inlier_points(best_chain, line, config_.line_distance_threshold_m)};
}

YellowCenterline::SecondLineResult YellowCenterline::fit_connected_second_line(
  const std::vector<MetricPoint> & points,
  const LineModel & line1,
  const std::vector<MetricPoint> & line1_points) const
{
  SecondLineResult best;
  if (!line1.valid || line1_points.empty()) {
    return best;
  }
  const auto endpoints = line_endpoints(line1, line1_points);
  if (!endpoints.first.has_value() || !endpoints.second.has_value()) {
    return best;
  }
  const MetricPoint line1_start = *endpoints.first;
  const MetricPoint line1_end = *endpoints.second;
  const double line1_length = point_distance(line1_start, line1_end);
  if (line1_length < kEpsilon) {
    return best;
  }

  const double line1_end_x = std::max_element(
    line1_points.begin(), line1_points.end(),
    [](const MetricPoint & first, const MetricPoint & second) {
      return first.x < second.x;
    })->x;
  const double search_min = line1_end_x - config_.second_search_behind_line1_m;
  const double search_max = std::min(
    config_.x_max_m, line1_end_x + config_.second_search_ahead_line1_m);
  std::vector<MetricPoint> search_points;
  search_points.reserve(points.size());
  for (const MetricPoint & point : points) {
    if (point.x >= search_min && point.x <= search_max &&
      point_line_distance(point, line1) >= config_.line_distance_threshold_m)
    {
      search_points.push_back(point);
    }
  }
  if (search_points.size() < static_cast<std::size_t>(config_.min_second_line_inliers)) {
    return best;
  }

  const double line1_direction_x = (line1_end.x - line1_start.x) / line1_length;
  const double line1_direction_y = (line1_end.y - line1_start.y) / line1_length;
  auto corner_connects_to_line1_end = [&](const MetricPoint & corner) {
      if (point_distance(corner, line1_end) > config_.max_corner_endpoint_gap_m) {
        return false;
      }
      const double beyond_end =
        (corner.x - line1_end.x) * line1_direction_x +
        (corner.y - line1_end.y) * line1_direction_y;
      return beyond_end >= -config_.line_distance_threshold_m;
    };

  auto collect_chain = [&](const LineModel & line, const MetricPoint & corner,
      double direction_x, double direction_y) {
      std::vector<std::pair<double, MetricPoint>> ordered;
      ordered.reserve(search_points.size());
      for (const MetricPoint & point : search_points) {
        if (point_line_distance(point, line) >= config_.line_distance_threshold_m) {
          continue;
        }
        const double along =
          (point.x - corner.x) * direction_x +
          (point.y - corner.y) * direction_y;
        if (along >= -config_.line_distance_threshold_m) {
          ordered.emplace_back(along, point);
        }
      }
      std::sort(
        ordered.begin(), ordered.end(),
        [](const auto & first, const auto & second) {return first.first < second.first;});
      std::vector<MetricPoint> chain;
      chain.reserve(ordered.size());
      MetricPoint previous = corner;
      for (const auto & item : ordered) {
        if (point_distance(previous, item.second) > config_.max_second_line_point_gap_m) {
          break;
        }
        chain.push_back(item.second);
        previous = item.second;
      }
      return chain;
    };

  std::tuple<std::size_t, double, double> best_score{0U, 0.0, 0.0};
  for (std::size_t first = 0; first < search_points.size(); ++first) {
    for (std::size_t second = first + 1U; second < search_points.size(); ++second) {
      const LineModel candidate = completed_line_from_two_points(
        search_points[first], search_points[second]);
      if (!candidate.valid || line_angle_deg(line1, candidate) < config_.corner_min_angle_deg) {
        continue;
      }
      const auto candidate_corner = line_intersection(line1, candidate);
      if (!candidate_corner.has_value() ||
        candidate_corner->x < config_.x_min_m || candidate_corner->x > config_.x_max_m ||
        candidate_corner->y < config_.y_min_m || candidate_corner->y > config_.y_max_m ||
        !corner_connects_to_line1_end(*candidate_corner))
      {
        continue;
      }

      const auto base_direction = line_direction(candidate);
      for (const double sign : {1.0, -1.0}) {
        auto chain = collect_chain(
          candidate, *candidate_corner,
          base_direction.first * sign, base_direction.second * sign);
        if (chain.size() < static_cast<std::size_t>(config_.min_second_line_inliers) ||
          point_set_span(chain, candidate) < config_.min_second_line_span_m)
        {
          continue;
        }
        const LineModel refined = refine_line(chain);
        const auto refined_corner = line_intersection(line1, refined);
        if (!refined.valid || !refined_corner.has_value() ||
          !corner_connects_to_line1_end(*refined_corner) ||
          line_angle_deg(line1, refined) < config_.corner_min_angle_deg)
        {
          continue;
        }
        const auto refined_direction = line_direction(refined);
        chain = collect_chain(
          refined, *refined_corner,
          refined_direction.first * sign, refined_direction.second * sign);
        if (chain.size() < static_cast<std::size_t>(config_.min_second_line_inliers) ||
          point_set_span(chain, refined) < config_.min_second_line_span_m ||
          nearest_point_distance(*refined_corner, chain) > config_.max_corner_endpoint_gap_m)
        {
          continue;
        }

        int near_corner_count = 0;
        for (const MetricPoint & point : chain) {
          if (point_distance(*refined_corner, point) <= config_.max_corner_endpoint_gap_m) {
            ++near_corner_count;
          }
        }
        if (near_corner_count < config_.min_second_points_near_corner) {
          continue;
        }
        std::sort(
          chain.begin(), chain.end(),
          [&](const MetricPoint & left, const MetricPoint & right) {
            return point_distance(*refined_corner, left) <
                   point_distance(*refined_corner, right);
          });
        MetricPoint previous = *refined_corner;
        bool continuous = true;
        for (const MetricPoint & point : chain) {
          if (point_distance(previous, point) > config_.max_second_line_point_gap_m) {
            continuous = false;
            break;
          }
          previous = point;
        }
        if (!continuous) {
          continue;
        }

        const double span = point_set_span(chain, refined);
        const double total_gap =
          point_distance(*refined_corner, line1_end) +
          nearest_point_distance(*refined_corner, chain);
        const auto score = std::make_tuple(chain.size(), span, -total_gap);
        if (score > best_score) {
          best_score = score;
          best.line = refined;
          best.points = std::move(chain);
          best.corner = refined_corner;
        }
      }
    }
  }
  return best;
}

std::optional<MetricPoint> YellowCenterline::update_corner(
  const std::optional<MetricPoint> & candidate)
{
  if (!candidate.has_value()) {
    last_corner_candidate_.reset();
    consecutive_corner_frames_ = 0;
    return std::nullopt;
  }
  if (!last_corner_candidate_.has_value()) {
    consecutive_corner_frames_ = 1;
  } else if (point_distance(*candidate, *last_corner_candidate_) <=
    config_.corner_track_distance_m)
  {
    ++consecutive_corner_frames_;
  } else {
    consecutive_corner_frames_ = 1;
  }
  last_corner_candidate_ = candidate;
  if (consecutive_corner_frames_ < config_.corner_confirm_frames) {
    return std::nullopt;
  }
  return candidate;
}

YellowCenterlineResult YellowCenterline::process(
  const cv::Mat & frame, std::uint64_t frame_sequence)
{
  if (frame.empty() || frame.type() != CV_8UC3) {
    throw std::invalid_argument("input frame must be a non-empty CV_8UC3 image");
  }
  if (frame.cols != config_.image_width || frame.rows != config_.image_height) {
    throw std::invalid_argument("input frame dimensions do not match calibration");
  }

  YellowCenterlineResult result;
  result.frame_sequence = frame_sequence;
  const cv::Mat hsv_roi = make_hsv_roi(frame);
  cv::inRange(
    hsv_roi, config_.yellow_low, config_.yellow_high, strict_mask_buffer_);
  const std::vector<MetricPoint> metric_points = extract_centroids(
    strict_mask_buffer_, config_.roi_y_start);
  result.raw_centroid_count = metric_points.size();

  auto primary = fit_primary_line(metric_points);
  LineModel line1 = primary.first;
  std::vector<MetricPoint> line1_points = std::move(primary.second);
  std::vector<MetricPoint> distant_points;
  if (line1.valid && !line1_points.empty()) {
    const double line1_end_x = std::max_element(
      line1_points.begin(), line1_points.end(),
      [](const MetricPoint & first, const MetricPoint & second) {
        return first.x < second.x;
      })->x;
    distant_points = extract_distant_centroids(
      hsv_roi,
      std::max(config_.x_min_m, line1_end_x - config_.second_search_behind_line1_m),
      std::min(config_.x_max_m, line1_end_x + config_.second_search_ahead_line1_m));
  }

  SecondLineResult second = fit_connected_second_line(
    distant_points, line1, line1_points);
  const std::optional<MetricPoint> corner = update_corner(second.corner);
  if (!corner.has_value()) {
    second = {};
  }
  result.has_corner = corner.has_value();

  const auto line1_ends = line_endpoints(line1, line1_points);
  std::optional<MetricPoint> incoming_start = line1_ends.first;
  std::optional<MetricPoint> incoming_end = line1_ends.second;
  std::optional<MetricPoint> outgoing_end;
  if (corner.has_value() && incoming_start.has_value()) {
    incoming_end = corner;
    outgoing_end = farthest_projected_point(second.points, second.line, *corner);
    if (outgoing_end.has_value()) {
      append_segment(result.path, *incoming_start, *corner, config_.path_step_m, true);
      result.corner_index = result.path.empty() ? 0U : result.path.size() - 1U;
      append_segment(result.path, *corner, *outgoing_end, config_.path_step_m, false);
    }
  } else if (line1.valid && incoming_start.has_value() && incoming_end.has_value()) {
    append_segment(
      result.path, *incoming_start, *incoming_end, config_.path_step_m, true);
  }

  std::optional<FittedSegment> incoming_segment;
  if (line1.valid && incoming_start.has_value() && incoming_end.has_value() &&
    !line1_points.empty())
  {
    double squared_error = 0.0;
    for (const MetricPoint & point : line1_points) {
      const double error = point_line_distance(point, line1);
      squared_error += error * error;
    }
    incoming_segment = FittedSegment{
      normalize_angle(std::atan2(
        incoming_end->y - incoming_start->y,
        incoming_end->x - incoming_start->x)),
      std::sqrt(squared_error / static_cast<double>(line1_points.size())),
    };
  }

  double worst_rmse = incoming_segment.has_value() ? incoming_segment->rmse_m : 0.0;
  if (corner.has_value() && outgoing_end.has_value() && !second.points.empty()) {
    double squared_error = 0.0;
    for (const MetricPoint & point : second.points) {
      const double error = point_line_distance(point, second.line);
      squared_error += error * error;
    }
    worst_rmse = std::max(
      worst_rmse,
      std::sqrt(squared_error / static_cast<double>(second.points.size())));
  }

  result.accepted_centroid_count = line1_points.size() + second.points.size();
  result.valid = incoming_segment.has_value() && result.path.size() >= 2U;
  result.heading_rad = incoming_segment.has_value() ? incoming_segment->heading_rad : 0.0;
  if (incoming_segment.has_value() && !metric_points.empty()) {
    const double inlier_ratio = std::min(
      1.0,
      static_cast<double>(result.accepted_centroid_count) /
      static_cast<double>(metric_points.size()));
    const double error_score = std::max(
      0.0, 1.0 - worst_rmse / config_.line_distance_threshold_m);
    result.confidence = std::clamp(0.6 * inlier_ratio + 0.4 * error_score, 0.0, 1.0);
  }
  if (result.corner_index.has_value() && *result.corner_index < result.path.size()) {
    for (std::size_t index = 1; index <= *result.corner_index; ++index) {
      result.distance_to_corner_m += point_distance(
        result.path[index - 1U], result.path[index]);
    }
  }
  return result;
}

}  // namespace amet_yellow_centerline
