#include "amet_won/road_bev.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace amet_won
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1.0e-9;

}  // namespace

RoadBevProcessor::RoadBevProcessor(RoadBevConfig config)
: config_(std::move(config))
{
  if (config_.image_width <= 0 || config_.image_height <= 0) {
    throw std::invalid_argument("image dimensions must be positive");
  }
  if (config_.camera_z_m <= 0.0 || config_.bev_resolution_m <= 0.0 ||
    config_.bev_x_max_m <= config_.bev_x_min_m ||
    config_.bev_y_max_m <= config_.bev_y_min_m)
  {
    throw std::invalid_argument("camera or BEV geometry is invalid");
  }
  if (config_.drivable_center_min_area_px <= 0.0 ||
    config_.center_heading_threshold_deg < 0.0 ||
    config_.center_heading_threshold_deg >= 90.0 ||
    config_.center_heading_gain < 1.0 || config_.center_length_gain < 1.0 ||
    config_.center_max_heading_deg <= config_.center_heading_threshold_deg ||
    config_.center_max_heading_deg >= 90.0)
  {
    throw std::invalid_argument("drivable centre parameters are invalid");
  }

  fx_ = static_cast<double>(config_.image_width) /
    (2.0 * std::tan(config_.horizontal_fov_rad / 2.0));
  fy_ = fx_;
  cx_ = static_cast<double>(config_.image_width) / 2.0;
  cy_ = static_cast<double>(config_.image_height) / 2.0;
  const double pitch = config_.camera_pitch_down_deg * kPi / 180.0;
  pitch_sin_ = std::sin(pitch);
  pitch_cos_ = std::cos(pitch);
  bev_width_ = static_cast<int>(std::lround(
      (config_.bev_y_max_m - config_.bev_y_min_m) / config_.bev_resolution_m));
  bev_height_ = static_cast<int>(std::lround(
      (config_.bev_x_max_m - config_.bev_x_min_m) / config_.bev_resolution_m));
  build_bev_maps();
}

void RoadBevProcessor::build_bev_maps()
{
  bev_map_x_ = cv::Mat(bev_height_, bev_width_, CV_32FC1, cv::Scalar(-1.0F));
  bev_map_y_ = cv::Mat(bev_height_, bev_width_, CV_32FC1, cv::Scalar(-1.0F));
  for (int row = 0; row < bev_height_; ++row) {
    const double x = config_.bev_x_max_m -
      (static_cast<double>(row) + 0.5) * config_.bev_resolution_m;
    for (int column = 0; column < bev_width_; ++column) {
      const double y = config_.bev_y_max_m -
        (static_cast<double>(column) + 0.5) * config_.bev_resolution_m;
      const double delta_x = x - config_.camera_x_m;
      const double delta_y = y - config_.camera_y_m;
      const double delta_z = -config_.camera_z_m;
      const double optical_x = -delta_y;
      const double optical_y = -pitch_sin_ * delta_x - pitch_cos_ * delta_z;
      const double optical_z = pitch_cos_ * delta_x - pitch_sin_ * delta_z;
      if (optical_z <= kEpsilon) {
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

cv::Mat RoadBevProcessor::keep_vehicle_connected(const cv::Mat & road_mask) const
{
  cv::Mat binary;
  cv::compare(road_mask, 0, binary, cv::CMP_GT);
  cv::Mat labels;
  cv::Mat stats;
  cv::Mat centroids;
  const int count = cv::connectedComponentsWithStats(
    binary, labels, stats, centroids, 8, CV_32S);
  if (count <= 1) {
    return cv::Mat::zeros(road_mask.size(), CV_8UC1);
  }

  const int seed_x0 = std::clamp(
    static_cast<int>(std::floor(config_.image_width * config_.seed_x_min_ratio)),
    0, config_.image_width - 1);
  const int seed_x1 = std::clamp(
    static_cast<int>(std::ceil(config_.image_width * config_.seed_x_max_ratio)),
    seed_x0 + 1, config_.image_width);
  const int seed_y0 = std::clamp(
    static_cast<int>(std::floor(config_.image_height * config_.seed_y_min_ratio)),
    0, config_.image_height - 1);

  std::vector<unsigned char> keep(static_cast<std::size_t>(count), 0U);
  for (int y = seed_y0; y < config_.image_height; ++y) {
    const int * label_row = labels.ptr<int>(y);
    for (int x = seed_x0; x < seed_x1; ++x) {
      const int label = label_row[x];
      if (label > 0 && stats.at<int>(label, cv::CC_STAT_AREA) >= config_.min_component_area_px) {
        keep[static_cast<std::size_t>(label)] = 1U;
      }
    }
  }

  if (std::none_of(keep.begin() + 1, keep.end(), [](unsigned char value) {return value != 0U;})) {
    int largest_label = 0;
    int largest_area = 0;
    for (int label = 1; label < count; ++label) {
      const int area = stats.at<int>(label, cv::CC_STAT_AREA);
      if (area > largest_area) {
        largest_area = area;
        largest_label = label;
      }
    }
    if (largest_area >= config_.min_component_area_px) {
      keep[static_cast<std::size_t>(largest_label)] = 1U;
    }
  }

  cv::Mat connected = cv::Mat::zeros(road_mask.size(), CV_8UC1);
  for (int y = 0; y < labels.rows; ++y) {
    const int * label_row = labels.ptr<int>(y);
    unsigned char * output_row = connected.ptr<unsigned char>(y);
    for (int x = 0; x < labels.cols; ++x) {
      const int label = label_row[x];
      if (label > 0 && keep[static_cast<std::size_t>(label)] != 0U) {
        output_row[x] = 255U;
      }
    }
  }
  return connected;
}

MetricPoint RoadBevProcessor::bev_pixel_to_metric(double column, double row) const
{
  return {
    config_.bev_x_max_m - (row + 0.5) * config_.bev_resolution_m,
    config_.bev_y_max_m - (column + 0.5) * config_.bev_resolution_m,
  };
}

bool RoadBevProcessor::extract_drivable_center(
  const cv::Mat & drivable_bev,
  MetricPoint & center) const
{
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(
    drivable_bev.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  if (contours.empty()) {
    return false;
  }

  const auto largest = std::max_element(
    contours.begin(), contours.end(),
    [](const auto & lhs, const auto & rhs) {
      return cv::contourArea(lhs) < cv::contourArea(rhs);
    });
  const double area = cv::contourArea(*largest);
  const cv::Moments moments = cv::moments(*largest);
  if (area < config_.drivable_center_min_area_px || moments.m00 <= kEpsilon) {
    return false;
  }

  double center_column = moments.m10 / moments.m00;
  double center_row = moments.m01 / moments.m00;
  const int rounded_column = cvRound(center_column);
  const int rounded_row = cvRound(center_row);
  const bool inside =
    rounded_column >= 0 && rounded_column < drivable_bev.cols &&
    rounded_row >= 0 && rounded_row < drivable_bev.rows &&
    drivable_bev.at<unsigned char>(rounded_row, rounded_column) != 0U;

  // 오목한 영역의 모멘트 중심은 영역 밖에 생길 수 있다. Python bev.py와
  // 동일하게 가장 가까운 contour 내부 픽셀로 옮긴다.
  if (!inside) {
    cv::Mat component = cv::Mat::zeros(drivable_bev.size(), CV_8UC1);
    cv::drawContours(
      component, contours, static_cast<int>(largest - contours.begin()),
      cv::Scalar(255), cv::FILLED);
    std::vector<cv::Point> pixels;
    cv::findNonZero(component, pixels);
    if (pixels.empty()) {
      return false;
    }
    const auto nearest = std::min_element(
      pixels.begin(), pixels.end(),
      [&](const cv::Point & lhs, const cv::Point & rhs) {
        const double lhs_dx = static_cast<double>(lhs.x) - center_column;
        const double lhs_dy = static_cast<double>(lhs.y) - center_row;
        const double rhs_dx = static_cast<double>(rhs.x) - center_column;
        const double rhs_dy = static_cast<double>(rhs.y) - center_row;
        return lhs_dx * lhs_dx + lhs_dy * lhs_dy < rhs_dx * rhs_dx + rhs_dy * rhs_dy;
      });
    center_column = static_cast<double>(nearest->x);
    center_row = static_cast<double>(nearest->y);
  }

  center = bev_pixel_to_metric(center_column, center_row);
  return true;
}

RoadBevResult RoadBevProcessor::process(const cv::Mat & road_mask) const
{
  if (road_mask.empty() || road_mask.type() != CV_8UC1 ||
    road_mask.cols != config_.image_width || road_mask.rows != config_.image_height)
  {
    throw std::invalid_argument("road mask must be a 480x360 mono8 image");
  }

  RoadBevResult result;
  result.connected_road_mask = keep_vehicle_connected(road_mask);
  cv::remap(
    result.connected_road_mask, result.drivable_bev,
    bev_map_x_, bev_map_y_, cv::INTER_NEAREST,
    cv::BORDER_CONSTANT, cv::Scalar(0));
  result.valid = extract_drivable_center(result.drivable_bev, result.drivable_center);
  return result;
}

MetricPoint RoadBevProcessor::postprocess_drivable_target(const MetricPoint & center) const
{
  const MetricPoint anchor{config_.bev_x_min_m, 0.0};
  const double delta_x = center.x - anchor.x;
  const double delta_y = center.y - anchor.y;
  const double original_length = std::hypot(delta_x, delta_y);
  if (original_length <= kEpsilon) {
    return center;
  }

  double heading = std::atan2(delta_y, delta_x);
  const double threshold = config_.center_heading_threshold_deg * kPi / 180.0;
  if (std::abs(heading) <= threshold) {
    return center;
  }

  const double maximum_heading = config_.center_max_heading_deg * kPi / 180.0;
  heading = std::clamp(
    heading * config_.center_heading_gain,
    -maximum_heading, maximum_heading);
  const double requested_length = original_length * config_.center_length_gain;
  const double direction_x = std::cos(heading);
  const double direction_y = std::sin(heading);

  // 목표점이 BEV를 벗어나면 방향은 유지하고 경계까지의 길이만 사용한다.
  double available_length = requested_length;
  if (direction_x > kEpsilon) {
    available_length = std::min(
      available_length, (config_.bev_x_max_m - anchor.x) / direction_x);
  }
  if (direction_y > kEpsilon) {
    available_length = std::min(
      available_length, (config_.bev_y_max_m - anchor.y) / direction_y);
  } else if (direction_y < -kEpsilon) {
    available_length = std::min(
      available_length, (config_.bev_y_min_m - anchor.y) / direction_y);
  }
  available_length = std::max(0.0, available_length);
  return {
    anchor.x + available_length * direction_x,
    anchor.y + available_length * direction_y,
  };
}

cv::Point RoadBevProcessor::metric_to_bev_pixel(const MetricPoint & point) const
{
  return {
    std::clamp(
      cvRound((config_.bev_y_max_m - point.y) / config_.bev_resolution_m),
      0, bev_width_ - 1),
    std::clamp(
      cvRound((config_.bev_x_max_m - point.x) / config_.bev_resolution_m),
      0, bev_height_ - 1),
  };
}

cv::Mat RoadBevProcessor::remap_color_to_bev(const cv::Mat & frame) const
{
  if (frame.empty() || frame.type() != CV_8UC3 ||
    frame.cols != config_.image_width || frame.rows != config_.image_height)
  {
    throw std::invalid_argument("camera frame must be a 480x360 BGR image");
  }
  cv::Mat bev;
  cv::remap(
    frame, bev, bev_map_x_, bev_map_y_, cv::INTER_LINEAR,
    cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
  return bev;
}

}  // namespace amet_won
