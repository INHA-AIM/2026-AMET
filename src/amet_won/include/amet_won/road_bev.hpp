#pragma once

#include <optional>
#include <vector>

#include <opencv2/core.hpp>

namespace amet_won
{

struct MetricPoint
{
  double x{0.0};
  double y{0.0};
};

struct RoadRowSample
{
  int image_y{0};
  int left_image_x{0};
  int right_image_x{0};
  MetricPoint left;
  MetricPoint right;
};

struct RoadBevConfig
{
  int image_width{480};
  int image_height{360};
  // 원본 영상의 y=0~120은 사용하지 않고 y=121부터 가로행을 검사한다.
  int scan_y_start{121};
  int scan_row_step_px{4};
  int image_edge_margin_px{2};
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

  double minimum_road_width_m{0.20};
  double maximum_road_width_m{1.20};
  double seed_x_min_ratio{0.25};
  double seed_x_max_ratio{0.75};
  double seed_y_min_ratio{0.82};
};

struct RoadBevResult
{
  bool valid{false};
  cv::Mat connected_road_mask;
  cv::Mat drivable_bev;
  std::vector<RoadRowSample> rows;
  std::vector<MetricPoint> left_boundary;
  std::vector<MetricPoint> right_boundary;
};

class RoadBevProcessor
{
public:
  explicit RoadBevProcessor(RoadBevConfig config = {});

  RoadBevResult process(const cv::Mat & road_mask) const;
  std::optional<MetricPoint> pixel_to_ground(double u, double v) const;
  cv::Point metric_to_bev_pixel(const MetricPoint & point) const;
  cv::Mat remap_color_to_bev(const cv::Mat & frame) const;

  const RoadBevConfig & config() const noexcept {return config_;}
  int bev_width() const noexcept {return bev_width_;}
  int bev_height() const noexcept {return bev_height_;}

private:
  cv::Mat keep_vehicle_connected(const cv::Mat & road_mask) const;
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
