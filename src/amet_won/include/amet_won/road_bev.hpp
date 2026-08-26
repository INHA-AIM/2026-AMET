#pragma once

#include <opencv2/core.hpp>

namespace amet_won
{

struct MetricPoint
{
  double x{0.0};
  double y{0.0};
};

struct RoadBevConfig
{
  int image_width{480};
  int image_height{360};
  int min_component_area_px{200};

  double horizontal_fov_rad{1.7453};
  double camera_pitch_down_deg{21.0};
  double camera_x_m{0.107583};
  double camera_y_m{0.0};
  double camera_z_m{0.138362};

  double bev_x_min_m{0.15};
  double bev_x_max_m{2.00};
  double bev_y_min_m{-0.50};
  double bev_y_max_m{0.50};
  double bev_resolution_m{0.005};

  double drivable_center_min_area_px{1000.0};
  double center_heading_threshold_deg{17.0};
  double center_heading_gain{1.30};
  double center_length_gain{1.30};
  double center_max_heading_deg{80.0};
  double seed_x_min_ratio{0.25};
  double seed_x_max_ratio{0.75};
  double seed_y_min_ratio{0.82};
};

struct RoadBevResult
{
  bool valid{false};
  cv::Mat connected_road_mask;
  cv::Mat drivable_bev;
  MetricPoint drivable_center;
};

class RoadBevProcessor
{
public:
  explicit RoadBevProcessor(RoadBevConfig config = {});

  RoadBevResult process(const cv::Mat & road_mask) const;
  MetricPoint postprocess_drivable_target(const MetricPoint & center) const;
  cv::Point metric_to_bev_pixel(const MetricPoint & point) const;
  cv::Mat remap_color_to_bev(const cv::Mat & frame) const;

  const RoadBevConfig & config() const noexcept {return config_;}
  int bev_width() const noexcept {return bev_width_;}
  int bev_height() const noexcept {return bev_height_;}

private:
  cv::Mat keep_vehicle_connected(const cv::Mat & road_mask) const;
  bool extract_drivable_center(const cv::Mat & drivable_bev, MetricPoint & center) const;
  MetricPoint bev_pixel_to_metric(double column, double row) const;
  void build_bev_maps();

  RoadBevConfig config_;
  double fx_{0.0};
  double fy_{0.0};
  double cx_{0.0};
  double cy_{0.0};
  double pitch_sin_{0.0};
  double pitch_cos_{0.0};
  int bev_width_{0};
  int bev_height_{0};
  cv::Mat bev_map_x_;
  cv::Mat bev_map_y_;
};

}  // namespace amet_won
