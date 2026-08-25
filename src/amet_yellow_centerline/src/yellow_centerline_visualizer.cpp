#include "amet_yellow_centerline/yellow_centerline_visualizer.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

namespace amet_yellow_centerline
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kResolutionM = 0.005;

cv::Scalar path_color(
  const YellowCenterlineResult & result,
  std::size_t segment_end_index)
{
  if (result.corner_index.has_value() && segment_end_index > *result.corner_index) {
    return cv::Scalar(0, 255, 255);  // line2: yellow
  }
  return cv::Scalar(0, 255, 0);  // line1: green
}

}  // namespace

YellowCenterlineVisualizer::YellowCenterlineVisualizer(
  YellowCenterlineConfig config,
  std::string window_name)
: config_(std::move(config)), window_name_(std::move(window_name))
{
  fx_ = static_cast<double>(config_.image_width) /
    (2.0 * std::tan(config_.horizontal_fov_rad / 2.0));
  fy_ = fx_;
  cx_ = static_cast<double>(config_.image_width) / 2.0;
  cy_ = static_cast<double>(config_.image_height) / 2.0;
  const double pitch = config_.camera_pitch_down_deg * kPi / 180.0;
  pitch_sin_ = std::sin(pitch);
  pitch_cos_ = std::cos(pitch);
  bev_width_ = static_cast<int>(std::lround(
      (config_.y_max_m - config_.y_min_m) / kResolutionM));
  bev_height_ = static_cast<int>(std::lround(
      (config_.x_max_m - config_.x_min_m) / kResolutionM));
  build_bev_maps();

  cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
  cv::resizeWindow(window_name_, 1100, 600);
}

void YellowCenterlineVisualizer::build_bev_maps()
{
  bev_map_x_ = cv::Mat(bev_height_, bev_width_, CV_32FC1, cv::Scalar(-1.0F));
  bev_map_y_ = cv::Mat(bev_height_, bev_width_, CV_32FC1, cv::Scalar(-1.0F));

  for (int row = 0; row < bev_height_; ++row) {
    const double x = config_.x_max_m -
      (static_cast<double>(row) + 0.5) * kResolutionM;
    for (int column = 0; column < bev_width_; ++column) {
      const double y = config_.y_max_m -
        (static_cast<double>(column) + 0.5) * kResolutionM;
      const double delta_x = x - config_.camera_x_m;
      const double delta_y = y - config_.camera_y_m;
      const double delta_z = -config_.camera_z_m;
      const double optical_x = -delta_y;
      const double optical_y = -pitch_sin_ * delta_x - pitch_cos_ * delta_z;
      const double optical_z = pitch_cos_ * delta_x - pitch_sin_ * delta_z;
      if (optical_z <= 1.0e-8) {
        continue;
      }
      const double source_x = fx_ * optical_x / optical_z + cx_;
      const double source_y = fy_ * optical_y / optical_z + cy_;
      if (source_x < 0.0 || source_x >= config_.image_width ||
        source_y < 0.0 || source_y >= config_.image_height)
      {
        continue;
      }
      bev_map_x_.at<float>(row, column) = static_cast<float>(source_x);
      bev_map_y_.at<float>(row, column) = static_cast<float>(source_y);
    }
  }
}

YellowCenterlineVisualizer::~YellowCenterlineVisualizer()
{
  cv::destroyWindow(window_name_);
}

std::optional<cv::Point> YellowCenterlineVisualizer::ground_to_pixel(
  const MetricPoint & point) const
{
  const double delta_x = point.x - config_.camera_x_m;
  const double delta_y = point.y - config_.camera_y_m;
  const double delta_z = -config_.camera_z_m;
  const double optical_x = -delta_y;
  const double optical_y = -pitch_sin_ * delta_x - pitch_cos_ * delta_z;
  const double optical_z = pitch_cos_ * delta_x - pitch_sin_ * delta_z;
  if (optical_z <= 1.0e-8) {
    return std::nullopt;
  }
  const cv::Point pixel(
    cvRound(fx_ * optical_x / optical_z + cx_),
    cvRound(fy_ * optical_y / optical_z + cy_));
  if (pixel.x < 0 || pixel.x >= config_.image_width ||
    pixel.y < 0 || pixel.y >= config_.image_height)
  {
    return std::nullopt;
  }
  return pixel;
}

cv::Point YellowCenterlineVisualizer::metric_to_canvas(const MetricPoint & point) const
{
  return {
    std::clamp(
      cvRound((config_.y_max_m - point.y) / kResolutionM),
      0, bev_width_ - 1),
    std::clamp(
      cvRound((config_.x_max_m - point.x) / kResolutionM),
      0, bev_height_ - 1),
  };
}

cv::Mat YellowCenterlineVisualizer::render(
  const cv::Mat & frame,
  const YellowCenterlineResult & result) const
{
  cv::Mat original = frame.clone();
  cv::line(
    original,
    cv::Point(0, config_.roi_y_start),
    cv::Point(config_.image_width - 1, config_.roi_y_start),
    cv::Scalar(100, 100, 100), 1);

  cv::Mat metric;
  cv::remap(
    frame,
    metric,
    bev_map_x_,
    bev_map_y_,
    cv::INTER_LINEAR,
    cv::BORDER_CONSTANT,
    cv::Scalar(0, 0, 0));
  for (double x = 0.25; x <= config_.x_max_m + 1.0e-8; x += 0.25) {
    cv::line(
      metric,
      metric_to_canvas({x, config_.y_min_m}),
      metric_to_canvas({x, config_.y_max_m}),
      cv::Scalar(55, 55, 55), 1);
  }
  for (double y = config_.y_min_m; y <= config_.y_max_m + 1.0e-8; y += 0.25) {
    cv::line(
      metric,
      metric_to_canvas({config_.x_min_m, y}),
      metric_to_canvas({config_.x_max_m, y}),
      cv::Scalar(55, 55, 55), 1);
  }

  for (std::size_t index = 1; index < result.path.size(); ++index) {
    const cv::Scalar color = path_color(result, index);
    const auto first_pixel = ground_to_pixel(result.path[index - 1U]);
    const auto second_pixel = ground_to_pixel(result.path[index]);
    if (first_pixel.has_value() && second_pixel.has_value()) {
      cv::line(original, *first_pixel, *second_pixel, color, 3, cv::LINE_AA);
    }
    cv::line(
      metric,
      metric_to_canvas(result.path[index - 1U]),
      metric_to_canvas(result.path[index]),
      color, 3, cv::LINE_AA);
  }

  if (result.corner_index.has_value() && *result.corner_index < result.path.size()) {
    const MetricPoint & corner = result.path[*result.corner_index];
    const auto original_corner = ground_to_pixel(corner);
    if (original_corner.has_value()) {
      cv::circle(original, *original_corner, 7, cv::Scalar(255, 0, 255), cv::FILLED);
    }
    cv::circle(
      metric, metric_to_canvas(corner), 7,
      cv::Scalar(255, 0, 255), cv::FILLED);
  }

  const std::string status = cv::format(
    "seq=%llu valid=%s points=%zu corner=%s heading=%.1fdeg",
    static_cast<unsigned long long>(result.frame_sequence),
    result.valid ? "true" : "false",
    result.path.size(),
    result.has_corner ? "true" : "false",
    result.heading_rad * 180.0 / kPi);
  cv::putText(
    original, status, cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX,
    0.45, result.valid ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255),
    1, cv::LINE_AA);
  cv::putText(
    metric, "COLOR BEV  GREEN=line1  YELLOW=line2  MAGENTA=corner",
    cv::Point(5, 17), cv::FONT_HERSHEY_SIMPLEX, 0.32,
    cv::Scalar(220, 220, 220), 1, cv::LINE_AA);

  cv::Mat metric_resized;
  const int metric_width = std::max(
    1, cvRound(static_cast<double>(bev_width_) * original.rows / bev_height_));
  cv::resize(metric, metric_resized, cv::Size(metric_width, original.rows));
  cv::Mat combined;
  cv::hconcat(std::vector<cv::Mat>{original, metric_resized}, combined);
  return combined;
}

bool YellowCenterlineVisualizer::show(
  const cv::Mat & frame,
  const YellowCenterlineResult & result)
{
  cv::imshow(window_name_, render(frame, result));
  const int key = cv::waitKey(1) & 0xff;
  return key != 'q' && key != 27;
}

}  // namespace amet_yellow_centerline
