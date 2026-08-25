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

  // 모델 출력의 각 가로행 양 끝을 각각 IPM한 결과다. 이미지에서 먼저
  // 검출했기 때문에 빨간 선 하나가 한 시점의 실제 좌우 도로폭을 나타낸다.
  for (const RoadRowSample & row : result.rows) {
    cv::line(
      canvas,
      processor_.metric_to_bev_pixel(row.left),
      processor_.metric_to_bev_pixel(row.right),
      cv::Scalar(0, 0, 255), 1, cv::LINE_AA);
  }

  for (std::size_t index = 1; index < result.left_boundary.size(); ++index) {
    cv::line(
      canvas,
      processor_.metric_to_bev_pixel(result.left_boundary[index - 1U]),
      processor_.metric_to_bev_pixel(result.left_boundary[index]),
      cv::Scalar(255, 255, 0), 2, cv::LINE_AA);
  }
  for (std::size_t index = 1; index < result.right_boundary.size(); ++index) {
    cv::line(
      canvas,
      processor_.metric_to_bev_pixel(result.right_boundary[index - 1U]),
      processor_.metric_to_bev_pixel(result.right_boundary[index]),
      cv::Scalar(255, 0, 255), 2, cv::LINE_AA);
  }

  cv::putText(
    canvas,
    cv::format(
      "road=%s rows=%zu  green=drivable red=row cyan/magenta=boundaries",
      result.valid ? "valid" : "invalid", result.rows.size()),
    cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.42,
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
