#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

namespace amet_yellow_centerline
{

struct MetricPoint
{
  double x{0.0};
  double y{0.0};
};

struct LineModel
{
  double a{0.0};
  double b{0.0};
  double c{0.0};
  bool valid{false};
};

struct YellowCenterlineConfig
{
  int image_width{480};
  int image_height{360};
  int roi_y_start{120};
  double horizontal_fov_rad{1.7453};

  // race 브랜치 bev.py와 동일한 경험적 BEV 카메라 모델.
  double camera_pitch_down_deg{21.0};
  double camera_x_m{0.107583};
  double camera_y_m{0.0};
  double camera_z_m{0.138362};

  cv::Scalar yellow_low{0, 69, 158};
  cv::Scalar yellow_high{18, 255, 255};
  cv::Scalar distant_yellow_low{0, 55, 100};
  cv::Scalar distant_yellow_high{18, 255, 255};

  double x_min_m{0.15};
  double x_max_m{2.00};
  double y_min_m{-0.50};
  double y_max_m{0.50};
  int min_component_area{4};
  int max_component_area{20000};

  double line_distance_threshold_m{0.03};
  int min_line_inliers{2};
  double corner_min_angle_deg{65.0};
  double primary_seed_max_x_m{0.75};
  double primary_start_x_window_m{0.12};
  double primary_max_point_gap_m{0.35};
  double primary_min_point_advance_m{0.02};
  double primary_min_span_m{0.12};
  double primary_start_reject_max_image_y_px{180.0};
  double primary_max_heading_deg{85.0};

  int min_second_line_inliers{3};
  double min_second_line_span_m{0.25};
  double max_corner_endpoint_gap_m{0.30};
  double max_second_line_point_gap_m{0.30};
  int min_second_points_near_corner{2};
  double second_search_behind_line1_m{0.05};
  double second_search_ahead_line1_m{0.50};
  int second_mask_row_margin_px{3};

  int corner_confirm_frames{2};
  double corner_track_distance_m{0.15};
  double path_step_m{0.03};
};

struct YellowCenterlineResult
{
  bool valid{false};
  std::uint64_t frame_sequence{0};
  double confidence{0.0};
  std::vector<MetricPoint> path;
  std::optional<std::size_t> corner_index;
  double heading_rad{0.0};
  bool has_corner{false};
  double distance_to_corner_m{0.0};
  std::size_t raw_centroid_count{0};
  std::size_t accepted_centroid_count{0};
};

class YellowCenterline
{
public:
  explicit YellowCenterline(YellowCenterlineConfig config = {});

  YellowCenterlineResult process(
    const cv::Mat & frame,
    std::uint64_t frame_sequence);

private:
  struct FittedSegment
  {
    double heading_rad{0.0};
    double rmse_m{0.0};
  };

  struct SecondLineResult
  {
    LineModel line;
    std::vector<MetricPoint> points;
    std::optional<MetricPoint> corner;
  };

  cv::Mat make_hsv_roi(const cv::Mat & frame) const;
  std::optional<MetricPoint> pixel_to_ground(double u, double v) const;
  std::optional<cv::Point2d> ground_to_pixel(double x, double y) const;
  std::pair<int, int> metric_x_range_to_image_rows(
    double metric_x_min,
    double metric_x_max) const;
  std::vector<MetricPoint> extract_centroids(
    const cv::Mat & mask,
    int row_start,
    std::optional<double> metric_x_min = std::nullopt,
    std::optional<double> metric_x_max = std::nullopt) const;
  std::vector<MetricPoint> extract_distant_centroids(
    const cv::Mat & hsv_roi,
    double metric_x_min,
    double metric_x_max) const;

  std::pair<LineModel, std::vector<MetricPoint>> fit_primary_line(
    const std::vector<MetricPoint> & points) const;
  SecondLineResult fit_connected_second_line(
    const std::vector<MetricPoint> & points,
    const LineModel & line1,
    const std::vector<MetricPoint> & line1_points) const;

  std::optional<MetricPoint> update_corner(
    const std::optional<MetricPoint> & candidate);

  YellowCenterlineConfig config_;
  double fx_{0.0};
  double fy_{0.0};
  double cx_{0.0};
  double cy_{0.0};
  double pitch_sin_{0.0};
  double pitch_cos_{0.0};

  // 프레임마다 크기와 형식이 같은 OpenCV 출력 버퍼를 재사용한다.
  // 이 검출기는 코너 추적 상태도 가지므로 단일 콜백에서 순차 사용한다.
  mutable cv::Mat hsv_roi_buffer_;
  mutable cv::Mat strict_mask_buffer_;
  mutable cv::Mat distant_mask_buffer_;
  mutable cv::Mat labels_buffer_;
  mutable cv::Mat stats_buffer_;
  mutable cv::Mat centroids_buffer_;

  std::optional<MetricPoint> last_corner_candidate_;
  int consecutive_corner_frames_{0};
};

}  // namespace amet_yellow_centerline
