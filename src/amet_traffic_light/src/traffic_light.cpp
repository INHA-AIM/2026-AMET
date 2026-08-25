#include "amet_traffic_light/traffic_light.hpp"

#include <stdexcept>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace amet_traffic_light
{

TrafficLight::TrafficLight(TrafficLightConfig config)
: config_(std::move(config))
{
  if (config_.roi_x_start < 0) {
    throw std::invalid_argument("roi_x_start must not be negative");
  }
  if (config_.red_pixel_threshold < 1 || config_.green_pixel_threshold < 1) {
    throw std::invalid_argument("pixel thresholds must be positive");
  }
}

TrafficLightResult TrafficLight::process(const cv::Mat & frame)
{
  if (frame.empty() || frame.type() != CV_8UC3) {
    throw std::invalid_argument("input frame must be a non-empty CV_8UC3 image");
  }
  if (frame.cols <= config_.roi_x_start) {
    return {};
  }

  const cv::Mat roi = frame.colRange(config_.roi_x_start, frame.cols);
  cv::cvtColor(roi, hsv_buffer_, cv::COLOR_BGR2HSV);

  cv::inRange(hsv_buffer_, config_.red1_low, config_.red1_high, red_mask1_buffer_);
  cv::inRange(hsv_buffer_, config_.red2_low, config_.red2_high, red_mask2_buffer_);
  cv::bitwise_or(red_mask1_buffer_, red_mask2_buffer_, red_mask_buffer_);
  cv::inRange(hsv_buffer_, config_.green_low, config_.green_high, green_mask_buffer_);

  TrafficLightResult result;
  result.red_pixels = cv::countNonZero(red_mask_buffer_);
  result.green_pixels = cv::countNonZero(green_mask_buffer_);

  // 기존 Python과 동일하게 두 색이 동시에 임계값을 넘으면 RED가 우선한다.
  if (result.red_pixels >= config_.red_pixel_threshold) {
    result.state = TrafficLightState::kRed;
  } else if (result.green_pixels >= config_.green_pixel_threshold) {
    result.state = TrafficLightState::kGreen;
  }
  return result;
}

const TrafficLightConfig & TrafficLight::config() const noexcept
{
  return config_;
}

const char * state_name(TrafficLightState state) noexcept
{
  switch (state) {
    case TrafficLightState::kRed:
      return "RED";
    case TrafficLightState::kGreen:
      return "GREEN";
    case TrafficLightState::kUnknown:
    default:
      return "UNKNOWN";
  }
}

}  // namespace amet_traffic_light
