#include <gtest/gtest.h>

#include <opencv2/imgproc.hpp>

#include "amet_traffic_light/traffic_light.hpp"

namespace
{

cv::Mat blank_frame()
{
  return cv::Mat::zeros(360, 480, CV_8UC3);
}

}  // namespace

TEST(TrafficLight, DetectsGreenInsideRightRoi)
{
  amet_traffic_light::TrafficLight detector;
  cv::Mat frame = blank_frame();
  cv::circle(frame, {390, 180}, 10, {0, 255, 0}, cv::FILLED);

  const auto result = detector.process(frame);
  EXPECT_EQ(result.state, amet_traffic_light::TrafficLightState::kGreen);
  EXPECT_GE(result.green_pixels, 50);
}

TEST(TrafficLight, IgnoresColorOutsideRoi)
{
  amet_traffic_light::TrafficLight detector;
  cv::Mat frame = blank_frame();
  cv::circle(frame, {150, 180}, 10, {0, 255, 0}, cv::FILLED);

  const auto result = detector.process(frame);
  EXPECT_EQ(result.state, amet_traffic_light::TrafficLightState::kUnknown);
  EXPECT_EQ(result.green_pixels, 0);
}

TEST(TrafficLight, RedHasPriorityWhenBothColorsPass)
{
  amet_traffic_light::TrafficLight detector;
  cv::Mat frame = blank_frame();
  cv::circle(frame, {350, 180}, 10, {0, 0, 255}, cv::FILLED);
  cv::circle(frame, {430, 180}, 10, {0, 255, 0}, cv::FILLED);

  const auto result = detector.process(frame);
  EXPECT_EQ(result.state, amet_traffic_light::TrafficLightState::kRed);
  EXPECT_GE(result.red_pixels, 50);
  EXPECT_GE(result.green_pixels, 50);
}
