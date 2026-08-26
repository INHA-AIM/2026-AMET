#include "amet_won/road_bev_visualizer.hpp"

#include <utility>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

namespace amet_won
{
RoadBevVisualizer::RoadBevVisualizer(
  const RoadBevProcessor & processor,
  std::string window_name)
: processor_(processor), window_name_(std::move(window_name))
{
  cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
  cv::resizeWindow(window_name_, 800, 900);
}

RoadBevVisualizer::~RoadBevVisualizer()
{
  cv::destroyWindow(window_name_);
}

cv::Mat RoadBevVisualizer::render(
  const cv::Mat & frame,
  const RoadBevResult & result) const
{
  cv::Mat canvas = processor_.remap_color_to_bev(frame);
  cv::Mat green(canvas.size(), canvas.type(), cv::Scalar(0, 180, 0));
  cv::Mat blended;
  cv::addWeighted(canvas, 0.65, green, 0.35, 0.0, blended);
  blended.copyTo(canvas, result.drivable_bev);

  if (result.valid) {
    const cv::Point vehicle_anchor(canvas.cols / 2, canvas.rows - 1);
    const MetricPoint processed_target =
      processor_.postprocess_drivable_target(result.drivable_center);
    const cv::Point processed_pixel = processor_.metric_to_bev_pixel(processed_target);
    cv::line(
      canvas, vehicle_anchor, processed_pixel,
      cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
    cv::circle(
      canvas, processed_pixel,
      6, cv::Scalar(0, 255, 255), cv::FILLED, cv::LINE_AA);
  }

  cv::putText(
    canvas,
    cv::format(
      "road=%s center=(%.2f, %.2f)m  green=drivable",
      result.valid ? "valid" : "invalid",
      result.drivable_center.x, result.drivable_center.y),
    cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.42,
    cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
  cv::putText(
    canvas, "red=postprocessed line  yellow=postprocessed target",
    cv::Point(8, 42), cv::FONT_HERSHEY_SIMPLEX, 0.34,
    cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
  return canvas;
}

bool RoadBevVisualizer::show(
  const cv::Mat & frame,
  const RoadBevResult & result) const
{
  cv::imshow(window_name_, render(frame, result));
  const int key = cv::waitKey(1) & 0xFF;
  return key != 'q' && key != 27;
}

}  // namespace amet_won
