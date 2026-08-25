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
  if (config_.scan_y_start < 0 || config_.scan_y_start >= config_.image_height ||
    config_.scan_row_step_px <= 0)
  {
    throw std::invalid_argument("scan row parameters are invalid");
  }
  if (config_.camera_z_m <= 0.0 || config_.bev_resolution_m <= 0.0 ||
    config_.bev_x_max_m <= config_.bev_x_min_m ||
    config_.bev_y_max_m <= config_.bev_y_min_m)
  {
    throw std::invalid_argument("camera or BEV geometry is invalid");
  }
  if (config_.minimum_road_width_m <= 0.0 ||
    config_.maximum_road_width_m <= config_.minimum_road_width_m)
  {
    throw std::invalid_argument("road width limits are invalid");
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

std::optional<MetricPoint> RoadBevProcessor::pixel_to_ground(double u, double v) const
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
  return MetricPoint{
    config_.camera_x_m + scale * ray_x,
    config_.camera_y_m + scale * ray_y,
  };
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

  const int left_limit = config_.image_edge_margin_px;
  const int right_limit = config_.image_width - 1 - config_.image_edge_margin_px;
  for (int image_y = config_.image_height - 1;
    image_y >= config_.scan_y_start; image_y -= config_.scan_row_step_px)
  {
    const unsigned char * row = result.connected_road_mask.ptr<unsigned char>(image_y);
    int left_image_x = 0;
    while (left_image_x < config_.image_width && row[left_image_x] == 0U) {
      ++left_image_x;
    }
    if (left_image_x == config_.image_width) {
      continue;
    }
    int right_image_x = config_.image_width - 1;
    while (right_image_x > left_image_x && row[right_image_x] == 0U) {
      --right_image_x;
    }
    if (left_image_x <= left_limit || right_image_x >= right_limit ||
      right_image_x <= left_image_x)
    {
      continue;
    }

    const auto left = pixel_to_ground(left_image_x, image_y);
    const auto right = pixel_to_ground(right_image_x, image_y);
    if (!left.has_value() || !right.has_value()) {
      continue;
    }
    const double x = 0.5 * (left->x + right->x);
    const double width = left->y - right->y;
    if (x < config_.bev_x_min_m || x > config_.bev_x_max_m ||
      left->y < config_.bev_y_min_m || left->y > config_.bev_y_max_m ||
      right->y < config_.bev_y_min_m || right->y > config_.bev_y_max_m ||
      width < config_.minimum_road_width_m || width > config_.maximum_road_width_m)
    {
      continue;
    }

    result.rows.push_back({image_y, left_image_x, right_image_x, *left, *right});
    result.left_boundary.push_back(*left);
    result.right_boundary.push_back(*right);
  }
  result.valid = result.rows.size() >= 3U && cv::countNonZero(result.drivable_bev) > 0;
  return result;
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
