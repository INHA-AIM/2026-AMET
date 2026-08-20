#include "yellow_centerline.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace amet_perception
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1.0e-8;

double point_distance(const MetricPoint & first, const MetricPoint & second)
{
  return std::hypot(first.x - second.x, first.y - second.y);
}

double point_line_distance(const MetricPoint & point, const LineModel & line)
{
  return std::abs(line.a * point.x + line.b * point.y + line.c);
}

LineModel line_from_two_points(const MetricPoint & first, const MetricPoint & second)
{
  const double dx = second.x - first.x;
  const double dy = second.y - first.y;
  const double length = std::hypot(dx, dy);
  if (length < kEpsilon) {
    return {};
  }

  LineModel line;
  line.a = dy / length;
  line.b = -dx / length;
  line.c = -(line.a * first.x + line.b * first.y);
  line.valid = true;
  return line;
}

MetricPoint project_point_to_line(const MetricPoint & point, const LineModel & line)
{
  const double distance = line.a * point.x + line.b * point.y + line.c;
  return {
    point.x - distance * line.a,
    point.y - distance * line.b,
  };
}

cv::Vec2d line_direction(const LineModel & line)
{
  const cv::Vec2d direction{-line.b, line.a};
  const double norm = cv::norm(direction);
  if (norm < kEpsilon) {
    return {0.0, 0.0};
  }
  return direction / norm;
}

double line_angle_deg(const LineModel & first, const LineModel & second)
{
  const cv::Vec2d first_direction = line_direction(first);
  const cv::Vec2d second_direction = line_direction(second);
  const double dot = std::clamp(
    std::abs(first_direction.dot(second_direction)), 0.0, 1.0);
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
  const std::vector<MetricPoint> & points, const LineModel & line,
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

void append_segment(
  std::vector<MetricPoint> & path, const MetricPoint & start,
  const MetricPoint & end, double step_m, bool include_start)
{
  const double length = point_distance(start, end);
  if (length < kEpsilon) {
    return;
  }

  const int steps = std::max(1, static_cast<int>(std::ceil(length / step_m)));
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

cv::Mat pad_to_width(const cv::Mat & image, int width)
{
  if (image.cols >= width) {
    return image;
  }
  cv::Mat padded;
  cv::copyMakeBorder(
    image, padded, 0, 0, 0, width - image.cols,
    cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
  return padded;
}

}  // namespace

DebugMode parse_debug_mode(const std::string & value)
{
  std::string normalized = value;
  std::transform(
    normalized.begin(), normalized.end(), normalized.begin(),
    [](unsigned char character) {return static_cast<char>(std::tolower(character));});

  if (normalized == "off") {
    return DebugMode::kOff;
  }
  if (normalized == "light") {
    return DebugMode::kLight;
  }
  if (normalized == "full") {
    return DebugMode::kFull;
  }
  throw std::invalid_argument("debug_mode must be one of: off, light, full");
}

const char * debug_mode_name(DebugMode mode)
{
  switch (mode) {
    case DebugMode::kOff:
      return "OFF";
    case DebugMode::kLight:
      return "LIGHT";
    case DebugMode::kFull:
      return "FULL";
  }
  return "UNKNOWN";
}

YellowCenterline::YellowCenterline(YellowCenterlineConfig config)
: config_(std::move(config))
{
  if (config_.image_width <= 0 || config_.image_height <= 0) {
    throw std::invalid_argument("image dimensions must be positive");
  }
  if (config_.roi_y_start < 0 || config_.roi_y_start >= config_.image_height) {
    throw std::invalid_argument("roi_y_start must be inside the input image");
  }
  if (config_.horizontal_fov_rad <= 0.0 || config_.horizontal_fov_rad >= kPi) {
    throw std::invalid_argument("horizontal_fov_rad must be between 0 and pi");
  }
  if (config_.camera_z_m <= 0.0 || config_.resolution_m_per_pixel <= 0.0) {
    throw std::invalid_argument("camera height and BEV resolution must be positive");
  }
  if (config_.x_max_m <= config_.x_min_m || config_.y_max_m <= config_.y_min_m) {
    throw std::invalid_argument("metric bounds are invalid");
  }
  if (config_.ransac_iterations <= 0 || config_.min_line_inliers < 2) {
    throw std::invalid_argument("RANSAC parameters are invalid");
  }
  if (config_.path_step_m <= 0.0) {
    throw std::invalid_argument("path_step_m must be positive");
  }

  fx_ = static_cast<double>(config_.image_width) /
    (2.0 * std::tan(config_.horizontal_fov_rad / 2.0));
  fy_ = fx_;
  cx_ = static_cast<double>(config_.image_width) / 2.0;
  cy_ = static_cast<double>(config_.image_height) / 2.0;

  const double pitch_rad = config_.camera_pitch_down_deg * kPi / 180.0;
  pitch_sin_ = std::sin(pitch_rad);
  pitch_cos_ = std::cos(pitch_rad);

  bev_width_ = static_cast<int>(std::lround(
      (config_.y_max_m - config_.y_min_m) / config_.resolution_m_per_pixel));
  bev_height_ = static_cast<int>(std::lround(
      (config_.x_max_m - config_.x_min_m) / config_.resolution_m_per_pixel));
}

int YellowCenterline::bev_width() const noexcept
{
  return bev_width_;
}

int YellowCenterline::bev_height() const noexcept
{
  return bev_height_;
}

cv::Mat YellowCenterline::make_yellow_roi_mask(const cv::Mat & frame) const
{
  const cv::Rect roi_rect(
    0, config_.roi_y_start, config_.image_width,
    config_.image_height - config_.roi_y_start);
  cv::Mat hsv;
  cv::Mat mask;
  cv::cvtColor(frame(roi_rect), hsv, cv::COLOR_BGR2HSV);
  cv::inRange(hsv, config_.yellow_low, config_.yellow_high, mask);
  return mask;
}

std::optional<MetricPoint> YellowCenterline::pixel_to_ground(double u, double v) const
{
  const double normalized_x = (u - cx_) / fx_;
  const double normalized_y = (v - cy_) / fy_;

  // Camera optical axes expressed in the vehicle base frame:
  // optical +X = vehicle right, +Y = down, +Z = forward.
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

std::optional<cv::Point2f> YellowCenterline::ground_to_pixel(double x, double y) const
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

  return cv::Point2f(
    static_cast<float>(fx_ * optical_x / optical_z + cx_),
    static_cast<float>(fy_ * optical_y / optical_z + cy_));
}

cv::Point YellowCenterline::metric_to_canvas(const MetricPoint & point) const
{
  const int u = static_cast<int>(std::lround(
      (config_.y_max_m - point.y) / config_.resolution_m_per_pixel));
  const int v = static_cast<int>(std::lround(
      (config_.x_max_m - point.x) / config_.resolution_m_per_pixel));
  return {
    std::clamp(u, 0, bev_width_ - 1),
    std::clamp(v, 0, bev_height_ - 1),
  };
}

std::vector<Detection> YellowCenterline::extract_detections(const cv::Mat & roi_mask) const
{
  cv::Mat labels;
  cv::Mat stats;
  cv::Mat centroids;
  const int label_count = cv::connectedComponentsWithStats(
    roi_mask, labels, stats, centroids, 8, CV_32S);

  std::vector<Detection> detections;
  for (int label = 1; label < label_count; ++label) {
    const int area = stats.at<int>(label, cv::CC_STAT_AREA);
    if (area < config_.min_component_area || area > config_.max_component_area) {
      continue;
    }

    const double u = centroids.at<double>(label, 0);
    const double v = centroids.at<double>(label, 1) + config_.roi_y_start;
    const std::optional<MetricPoint> metric = pixel_to_ground(u, v);
    if (!metric.has_value()) {
      continue;
    }
    if (
      metric->x < config_.x_min_m || metric->x > config_.x_max_m ||
      metric->y < config_.y_min_m || metric->y > config_.y_max_m)
    {
      continue;
    }

    detections.push_back({
      cv::Point2f(static_cast<float>(u), static_cast<float>(v)),
      *metric,
      area,
    });
  }

  std::sort(
    detections.begin(), detections.end(),
    [](const Detection & first, const Detection & second) {
      return first.metric_point.x < second.metric_point.x;
    });
  return detections;
}

LineModel YellowCenterline::refine_line(
  const std::vector<MetricPoint> & points,
  const std::vector<std::size_t> & inlier_indices) const
{
  if (inlier_indices.size() < 2U) {
    return {};
  }

  std::vector<cv::Point2f> fit_points;
  fit_points.reserve(inlier_indices.size());
  for (const std::size_t index : inlier_indices) {
    fit_points.emplace_back(
      static_cast<float>(points[index].x),
      static_cast<float>(points[index].y));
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

LineModel YellowCenterline::fit_line_ransac(const std::vector<MetricPoint> & points) const
{
  if (points.size() < 2U) {
    return {};
  }

  std::mt19937 random_engine(42U);
  std::uniform_int_distribution<std::size_t> distribution(0U, points.size() - 1U);
  std::vector<std::size_t> best_inliers;

  for (int iteration = 0; iteration < config_.ransac_iterations; ++iteration) {
    const std::size_t first_index = distribution(random_engine);
    std::size_t second_index = distribution(random_engine);
    while (second_index == first_index) {
      second_index = distribution(random_engine);
    }

    const LineModel candidate = line_from_two_points(
      points[first_index], points[second_index]);
    if (!candidate.valid) {
      continue;
    }

    std::vector<std::size_t> inliers;
    for (std::size_t index = 0; index < points.size(); ++index) {
      if (point_line_distance(points[index], candidate) <
        config_.ransac_distance_threshold_m)
      {
        inliers.push_back(index);
      }
    }
    if (inliers.size() > best_inliers.size()) {
      best_inliers = std::move(inliers);
    }
  }

  if (best_inliers.size() < static_cast<std::size_t>(config_.min_line_inliers)) {
    return {};
  }
  return refine_line(points, best_inliers);
}

std::vector<MetricPoint> YellowCenterline::get_inlier_points(
  const std::vector<MetricPoint> & points, const LineModel & line) const
{
  std::vector<MetricPoint> inliers;
  if (!line.valid) {
    return inliers;
  }
  for (const MetricPoint & point : points) {
    if (point_line_distance(point, line) < config_.ransac_distance_threshold_m) {
      inliers.push_back(point);
    }
  }
  return inliers;
}

std::vector<MetricPoint> YellowCenterline::remove_inliers(
  const std::vector<MetricPoint> & points, const LineModel & line) const
{
  if (!line.valid) {
    return points;
  }
  std::vector<MetricPoint> remaining;
  for (const MetricPoint & point : points) {
    if (point_line_distance(point, line) >= config_.ransac_distance_threshold_m) {
      remaining.push_back(point);
    }
  }
  return remaining;
}

void YellowCenterline::build_path(PerceptionResult & result) const
{
  if (result.line1.valid && result.line2.valid) {
    const double angle = line_angle_deg(result.line1, result.line2);
    const std::optional<MetricPoint> candidate = line_intersection(
      result.line1, result.line2);
    if (
      angle >= config_.corner_min_angle_deg && candidate.has_value() &&
      candidate->x >= config_.x_min_m && candidate->x <= config_.x_max_m &&
      candidate->y >= config_.y_min_m && candidate->y <= config_.y_max_m)
    {
      result.corner = candidate;
    }
  }

  if (result.corner.has_value()) {
    const std::optional<MetricPoint> near1 = nearest_projected_point(
      result.line1_points, result.line1);
    const std::optional<MetricPoint> near2 = nearest_projected_point(
      result.line2_points, result.line2);
    if (!near1.has_value() || !near2.has_value()) {
      return;
    }

    const bool first_is_incoming =
      std::hypot(near1->x, near1->y) <= std::hypot(near2->x, near2->y);
    const LineModel & incoming_line = first_is_incoming ? result.line1 : result.line2;
    const LineModel & outgoing_line = first_is_incoming ? result.line2 : result.line1;
    const std::vector<MetricPoint> & incoming_points =
      first_is_incoming ? result.line1_points : result.line2_points;
    const std::vector<MetricPoint> & outgoing_points =
      first_is_incoming ? result.line2_points : result.line1_points;

    const std::optional<MetricPoint> start = nearest_projected_point(
      incoming_points, incoming_line);
    const std::optional<MetricPoint> end = farthest_projected_point(
      outgoing_points, outgoing_line, *result.corner);
    if (!start.has_value() || !end.has_value()) {
      return;
    }

    append_segment(result.path, *start, *result.corner, config_.path_step_m, true);
    append_segment(result.path, *result.corner, *end, config_.path_step_m, false);
    return;
  }

  if (!result.line1.valid) {
    return;
  }
  const std::optional<MetricPoint> start = nearest_projected_point(
    result.line1_points, result.line1);
  if (!start.has_value()) {
    return;
  }
  const std::optional<MetricPoint> end = farthest_projected_point(
    result.line1_points, result.line1, *start);
  if (!end.has_value()) {
    return;
  }
  append_segment(result.path, *start, *end, config_.path_step_m, true);
}

void YellowCenterline::calculate_control_errors(PerceptionResult & result) const
{
  if (result.path.size() < 2U) {
    result.valid = false;
    return;
  }

  std::size_t target_index = 0U;
  double best_difference = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0; index < result.path.size(); ++index) {
    const double difference = std::abs(
      result.path[index].x - config_.control_lookahead_m);
    if (difference < best_difference) {
      best_difference = difference;
      target_index = index;
    }
  }

  std::size_t first_index = target_index;
  std::size_t second_index = target_index + 1U;
  if (second_index >= result.path.size()) {
    first_index = target_index - 1U;
    second_index = target_index;
  }

  const MetricPoint & first = result.path[first_index];
  const MetricPoint & second = result.path[second_index];
  const double dx = second.x - first.x;
  const double dy = second.y - first.y;
  if (std::hypot(dx, dy) < kEpsilon) {
    result.valid = false;
    return;
  }

  // PerceptionState stores vehicle error relative to the detected path.
  // A path on the vehicle's left therefore means a negative vehicle error.
  result.lateral_error_m = -result.path[target_index].y;
  result.heading_error_rad = -std::atan2(dy, dx);
  result.valid = true;
}

PerceptionResult YellowCenterline::process(
  const cv::Mat & frame, bool retain_debug_mask) const
{
  if (frame.empty() || frame.type() != CV_8UC3) {
    throw std::invalid_argument("input frame must be a non-empty CV_8UC3 image");
  }
  if (frame.cols != config_.image_width || frame.rows != config_.image_height) {
    throw std::invalid_argument("input frame dimensions do not match camera calibration");
  }

  PerceptionResult result;
  const cv::Mat roi_mask = make_yellow_roi_mask(frame);
  result.detections = extract_detections(roi_mask);
  if (retain_debug_mask) {
    result.yellow_mask = cv::Mat::zeros(
      config_.image_height, config_.image_width, CV_8UC1);
    roi_mask.copyTo(result.yellow_mask.rowRange(
        config_.roi_y_start, config_.image_height));
  }

  std::vector<MetricPoint> points;
  points.reserve(result.detections.size());
  for (const Detection & detection : result.detections) {
    points.push_back(detection.metric_point);
  }

  result.line1 = fit_line_ransac(points);
  result.line1_points = get_inlier_points(points, result.line1);
  const std::vector<MetricPoint> remaining = remove_inliers(points, result.line1);
  result.line2 = fit_line_ransac(remaining);
  result.line2_points = get_inlier_points(remaining, result.line2);
  build_path(result);
  calculate_control_errors(result);
  return result;
}

void YellowCenterline::draw_metric_grid(cv::Mat & image) const
{
  double x = std::ceil(config_.x_min_m / 0.25) * 0.25;
  while (x <= config_.x_max_m + kEpsilon) {
    const cv::Point first = metric_to_canvas({x, config_.y_min_m});
    const cv::Point second = metric_to_canvas({x, config_.y_max_m});
    cv::line(image, first, second, cv::Scalar(70, 70, 70), 1);
    cv::putText(
      image, cv::format("%.2fm", x), cv::Point(3, std::max(12, first.y - 3)),
      cv::FONT_HERSHEY_SIMPLEX, 0.3, cv::Scalar(180, 180, 180), 1, cv::LINE_AA);
    x += 0.25;
  }

  double y = std::ceil(config_.y_min_m / 0.25) * 0.25;
  while (y <= config_.y_max_m + kEpsilon) {
    cv::line(
      image,
      metric_to_canvas({config_.x_min_m, y}),
      metric_to_canvas({config_.x_max_m, y}),
      cv::Scalar(70, 70, 70), 1);
    y += 0.25;
  }
}

void YellowCenterline::draw_fitted_segment(
  cv::Mat & image, const LineModel & line,
  const std::vector<MetricPoint> & inliers, const cv::Scalar & color) const
{
  if (!line.valid || inliers.size() < 2U) {
    return;
  }

  const cv::Vec2d direction = line_direction(line);
  std::vector<std::pair<double, MetricPoint>> projected;
  projected.reserve(inliers.size());
  for (const MetricPoint & point : inliers) {
    const MetricPoint on_line = project_point_to_line(point, line);
    projected.emplace_back(
      on_line.x * direction[0] + on_line.y * direction[1], on_line);
  }
  std::sort(
    projected.begin(), projected.end(),
    [](const auto & first, const auto & second) {return first.first < second.first;});
  cv::line(
    image, metric_to_canvas(projected.front().second),
    metric_to_canvas(projected.back().second), color, 2, cv::LINE_AA);
}

cv::Mat YellowCenterline::draw_original(
  const cv::Mat & frame, const PerceptionResult & result) const
{
  cv::Mat debug = frame.clone();
  cv::line(
    debug, cv::Point(0, config_.roi_y_start),
    cv::Point(config_.image_width - 1, config_.roi_y_start),
    cv::Scalar(100, 100, 100), 1);

  for (std::size_t index = 0; index < result.detections.size(); ++index) {
    const cv::Point center(
      cvRound(result.detections[index].image_point.x),
      cvRound(result.detections[index].image_point.y));
    cv::circle(debug, center, 5, cv::Scalar(0, 0, 255), cv::FILLED, cv::LINE_AA);
    cv::putText(
      debug, std::to_string(index), center + cv::Point(6, -6),
      cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 0, 255), 1, cv::LINE_AA);
  }
  return debug;
}

cv::Mat YellowCenterline::draw_metric_canvas(const PerceptionResult & result) const
{
  cv::Mat canvas = cv::Mat::zeros(bev_height_, bev_width_, CV_8UC3);
  draw_metric_grid(canvas);

  for (std::size_t index = 0; index < result.detections.size(); ++index) {
    const cv::Point pixel = metric_to_canvas(result.detections[index].metric_point);
    cv::circle(canvas, pixel, 5, cv::Scalar(0, 0, 255), cv::FILLED, cv::LINE_AA);
    cv::putText(
      canvas, std::to_string(index), pixel + cv::Point(5, -5),
      cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(0, 0, 255), 1, cv::LINE_AA);
  }

  draw_fitted_segment(
    canvas, result.line1, result.line1_points, cv::Scalar(255, 0, 0));
  draw_fitted_segment(
    canvas, result.line2, result.line2_points, cv::Scalar(0, 255, 255));

  if (result.corner.has_value()) {
    cv::circle(
      canvas, metric_to_canvas(*result.corner), 8,
      cv::Scalar(255, 0, 255), cv::FILLED, cv::LINE_AA);
  }
  for (std::size_t index = 0; index < result.path.size(); ++index) {
    const cv::Point current = metric_to_canvas(result.path[index]);
    cv::circle(canvas, current, 2, cv::Scalar(0, 255, 0), cv::FILLED, cv::LINE_AA);
    if (index > 0U) {
      cv::line(
        canvas, metric_to_canvas(result.path[index - 1U]), current,
        cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    }
  }

  cv::putText(
    canvas, result.valid ? "VALID" : "INVALID", cv::Point(5, 15),
    cv::FONT_HERSHEY_SIMPLEX, 0.4,
    result.valid ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 1, cv::LINE_AA);
  return canvas;
}

cv::Mat YellowCenterline::render_light(
  const cv::Mat & frame, const PerceptionResult & result) const
{
  std::vector<cv::Mat> panels{draw_original(frame, result), draw_metric_canvas(result)};
  cv::Mat combined;
  cv::hconcat(panels, combined);
  return combined;
}

void YellowCenterline::ensure_ipm_maps()
{
  if (!map_x_.empty() && !map_y_.empty()) {
    return;
  }

  map_x_ = cv::Mat(bev_height_, bev_width_, CV_32FC1, cv::Scalar(-1.0F));
  map_y_ = cv::Mat(bev_height_, bev_width_, CV_32FC1, cv::Scalar(-1.0F));
  for (int bev_v = 0; bev_v < bev_height_; ++bev_v) {
    const double x = config_.x_max_m -
      (static_cast<double>(bev_v) + 0.5) * config_.resolution_m_per_pixel;
    for (int bev_u = 0; bev_u < bev_width_; ++bev_u) {
      const double y = config_.y_max_m -
        (static_cast<double>(bev_u) + 0.5) * config_.resolution_m_per_pixel;
      const std::optional<cv::Point2f> pixel = ground_to_pixel(x, y);
      if (
        pixel.has_value() && pixel->x >= 0.0F && pixel->x < config_.image_width &&
        pixel->y >= 0.0F && pixel->y < config_.image_height)
      {
        map_x_.at<float>(bev_v, bev_u) = pixel->x;
        map_y_.at<float>(bev_v, bev_u) = pixel->y;
      }
    }
  }
}

cv::Mat YellowCenterline::render_full(
  const cv::Mat & frame, const PerceptionResult & result)
{
  ensure_ipm_maps();

  cv::Mat color_bev;
  cv::remap(
    frame, color_bev, map_x_, map_y_, cv::INTER_LINEAR,
    cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));

  cv::Mat full_mask = result.yellow_mask;
  if (full_mask.empty()) {
    full_mask = cv::Mat::zeros(config_.image_height, config_.image_width, CV_8UC1);
    const cv::Mat roi_mask = make_yellow_roi_mask(frame);
    roi_mask.copyTo(full_mask.rowRange(config_.roi_y_start, config_.image_height));
  }
  cv::Mat mask_bev;
  cv::remap(
    full_mask, mask_bev, map_x_, map_y_, cv::INTER_NEAREST,
    cv::BORDER_CONSTANT, cv::Scalar(0));

  cv::Mat mask_bgr;
  cv::cvtColor(full_mask, mask_bgr, cv::COLOR_GRAY2BGR);
  cv::Mat metric_canvas = draw_metric_canvas(result);
  cv::Mat mask_bev_bgr;
  cv::cvtColor(mask_bev, mask_bev_bgr, cv::COLOR_GRAY2BGR);

  const cv::Mat original = draw_original(frame, result);
  const cv::Mat color_bev_padded = pad_to_width(color_bev, config_.image_width);
  const cv::Mat metric_padded = pad_to_width(metric_canvas, config_.image_width);
  cv::Mat top;
  cv::Mat bottom;
  cv::Mat combined;
  cv::hconcat(std::vector<cv::Mat>{original, mask_bgr}, top);
  cv::hconcat(std::vector<cv::Mat>{color_bev_padded, metric_padded}, bottom);
  cv::vconcat(std::vector<cv::Mat>{top, bottom}, combined);
  return combined;
}

}  // namespace amet_perception
