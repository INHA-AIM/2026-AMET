#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace amet_perception
{

enum class DebugMode
{
  kOff,
  kLight,
  kFull,
};

DebugMode parse_debug_mode(const std::string & value);
const char * debug_mode_name(DebugMode mode);

struct MetricPoint
{
  double x{0.0};
  double y{0.0};
};

struct Detection
{
  cv::Point2f image_point;
  MetricPoint metric_point;
  int area{0};
};

struct LineModel
{
  // a*x + b*y + c = 0
  double a{0.0};
  double b{0.0};
  double c{0.0};
  bool valid{false};
};

struct PerceptionResult
{
  std::vector<Detection> detections;
  LineModel line1;
  LineModel line2;
  std::vector<MetricPoint> line1_points;
  std::vector<MetricPoint> line2_points;
  std::optional<MetricPoint> corner;
  std::vector<MetricPoint> path;
  cv::Mat yellow_mask;
  double lateral_error_m{0.0};
  double heading_error_rad{0.0};
  bool valid{false};
};

struct YellowCenterlineConfig
{
  int image_width{480};
  int image_height{360};
  int roi_y_start{120};

  double horizontal_fov_rad{1.7453};
  double camera_pitch_down_deg{17.0};
  double camera_x_m{0.107583};
  double camera_y_m{0.0};
  double camera_z_m{0.138362};

  cv::Scalar yellow_low{0, 126, 98};
  cv::Scalar yellow_high{24, 255, 255};

  double x_min_m{0.20};
  double x_max_m{2.00};
  double y_min_m{-0.50};
  double y_max_m{0.50};
  double resolution_m_per_pixel{0.005};

  int min_component_area{4};
  int max_component_area{20000};

  int ransac_iterations{300};
  double ransac_distance_threshold_m{0.03};
  int min_line_inliers{2};
  double corner_min_angle_deg{65.0};
  double path_step_m{0.03};
  double control_lookahead_m{0.50};
};

class YellowCenterline
{
public:
  explicit YellowCenterline(YellowCenterlineConfig config);

  PerceptionResult process(const cv::Mat & frame, bool retain_debug_mask = false) const;
  cv::Mat render_light(const cv::Mat & frame, const PerceptionResult & result) const;
  cv::Mat render_full(const cv::Mat & frame, const PerceptionResult & result);

  int bev_width() const noexcept;
  int bev_height() const noexcept;

private:
  cv::Mat make_yellow_roi_mask(const cv::Mat & frame) const;
  std::optional<MetricPoint> pixel_to_ground(double u, double v) const;
  std::optional<cv::Point2f> ground_to_pixel(double x, double y) const;
  cv::Point metric_to_canvas(const MetricPoint & point) const;

  std::vector<Detection> extract_detections(const cv::Mat & roi_mask) const;
  LineModel fit_line_ransac(const std::vector<MetricPoint> & points) const;
  LineModel refine_line(
    const std::vector<MetricPoint> & points,
    const std::vector<std::size_t> & inlier_indices) const;
  std::vector<MetricPoint> get_inlier_points(
    const std::vector<MetricPoint> & points, const LineModel & line) const;
  std::vector<MetricPoint> remove_inliers(
    const std::vector<MetricPoint> & points, const LineModel & line) const;

  void build_path(PerceptionResult & result) const;
  void calculate_control_errors(PerceptionResult & result) const;

  cv::Mat draw_original(
    const cv::Mat & frame, const PerceptionResult & result) const;
  cv::Mat draw_metric_canvas(const PerceptionResult & result) const;
  void draw_metric_grid(cv::Mat & image) const;
  void draw_fitted_segment(
    cv::Mat & image, const LineModel & line,
    const std::vector<MetricPoint> & inliers, const cv::Scalar & color) const;

  void ensure_ipm_maps();

  YellowCenterlineConfig config_;
  double fx_{0.0};
  double fy_{0.0};
  double cx_{0.0};
  double cy_{0.0};
  double pitch_sin_{0.0};
  double pitch_cos_{1.0};
  int bev_width_{0};
  int bev_height_{0};
  cv::Mat map_x_;
  cv::Mat map_y_;
};

}  // namespace amet_perception
