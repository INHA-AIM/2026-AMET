#pragma once

#include <opencv2/core.hpp>

namespace amet_traffic_light
{

enum class TrafficLightState
{
  kUnknown,
  kRed,
  kGreen,
};

struct TrafficLightConfig
{
  int roi_x_start{300};

  cv::Scalar red1_low{0, 170, 156};
  cv::Scalar red1_high{8, 255, 255};
  cv::Scalar red2_low{170, 170, 156};
  cv::Scalar red2_high{179, 255, 255};
  cv::Scalar green_low{34, 113, 191};
  cv::Scalar green_high{85, 255, 255};

  int red_pixel_threshold{50};
  int green_pixel_threshold{50};
};

struct TrafficLightResult
{
  TrafficLightState state{TrafficLightState::kUnknown};
  int red_pixels{0};
  int green_pixels{0};
};

class TrafficLight
{
public:
  explicit TrafficLight(TrafficLightConfig config = {});

  TrafficLightResult process(const cv::Mat & frame);
  const TrafficLightConfig & config() const noexcept;

private:
  TrafficLightConfig config_;
  cv::Mat hsv_buffer_;
  cv::Mat red_mask1_buffer_;
  cv::Mat red_mask2_buffer_;
  cv::Mat red_mask_buffer_;
  cv::Mat green_mask_buffer_;
};

const char * state_name(TrafficLightState state) noexcept;

}  // namespace amet_traffic_light
