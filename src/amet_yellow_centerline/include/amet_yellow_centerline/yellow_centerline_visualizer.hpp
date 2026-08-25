#pragma once

#include <string>

#include <opencv2/core.hpp>

#include "amet_yellow_centerline/yellow_centerline.hpp"

namespace amet_yellow_centerline
{

class YellowCenterlineVisualizer
{
public:
  explicit YellowCenterlineVisualizer(
    YellowCenterlineConfig config,
    std::string window_name = "AMET Yellow Centerline C++");
  ~YellowCenterlineVisualizer();

  // q 또는 Esc가 눌리면 false를 반환한다.
  bool show(const cv::Mat & frame, const YellowCenterlineResult & result);

private:
  std::optional<cv::Point> ground_to_pixel(const MetricPoint & point) const;
  void build_bev_maps();
  cv::Point metric_to_canvas(const MetricPoint & point) const;
  cv::Mat render(
    const cv::Mat & frame,
    const YellowCenterlineResult & result) const;

  YellowCenterlineConfig config_;
  std::string window_name_;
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

}  // namespace amet_yellow_centerline
