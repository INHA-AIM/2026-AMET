#include <gtest/gtest.h>

#include <cmath>

#include <opencv2/imgproc.hpp>

#include "amet_won/road_bev.hpp"

TEST(RoadBevProcessor, FindsOneCenterInsideDrivableArea)
{
  amet_won::RoadBevConfig config;
  amet_won::RoadBevProcessor processor(config);
  cv::Mat mask = cv::Mat::zeros(config.image_height, config.image_width, CV_8UC1);
  const cv::Point polygon[] = {
    {220, 130}, {260, 130}, {470, 359}, {10, 359},
  };
  cv::fillConvexPoly(mask, polygon, 4, cv::Scalar(255));

  const amet_won::RoadBevResult result = processor.process(mask);
  EXPECT_TRUE(result.valid);
  EXPECT_EQ(result.drivable_bev.cols, 200);
  EXPECT_EQ(result.drivable_bev.rows, 370);
  const cv::Point center_pixel = processor.metric_to_bev_pixel(result.drivable_center);
  EXPECT_NE(result.drivable_bev.at<unsigned char>(center_pixel.y, center_pixel.x), 0U);
  EXPECT_GE(result.drivable_center.x, config.bev_x_min_m);
  EXPECT_LE(result.drivable_center.x, config.bev_x_max_m);
  EXPECT_GE(result.drivable_center.y, config.bev_y_min_m);
  EXPECT_LE(result.drivable_center.y, config.bev_y_max_m);
}

TEST(RoadBevProcessor, IgnoresDisconnectedRemoteIsland)
{
  amet_won::RoadBevConfig config;
  amet_won::RoadBevProcessor processor(config);
  cv::Mat mask = cv::Mat::zeros(config.image_height, config.image_width, CV_8UC1);
  cv::rectangle(mask, cv::Rect(120, 210, 240, 150), cv::Scalar(255), cv::FILLED);
  cv::rectangle(mask, cv::Rect(10, 90, 50, 50), cv::Scalar(255), cv::FILLED);

  const amet_won::RoadBevResult result = processor.process(mask);
  EXPECT_EQ(result.connected_road_mask.at<unsigned char>(100, 20), 0U);
  EXPECT_EQ(result.connected_road_mask.at<unsigned char>(300, 240), 255U);
}

TEST(RoadBevProcessor, AmplifiesLargeCenterHeadingAndLength)
{
  amet_won::RoadBevConfig config;
  config.center_heading_gain = 1.5;
  config.center_length_gain = 1.5;
  amet_won::RoadBevProcessor processor(config);

  const double pi = std::acos(-1.0);
  const double original_length = 0.30;
  const double original_heading = 30.0 * pi / 180.0;
  const amet_won::MetricPoint center{
    config.bev_x_min_m + original_length * std::cos(original_heading),
    original_length * std::sin(original_heading),
  };
  const amet_won::MetricPoint processed = processor.postprocess_drivable_target(center);
  const double processed_dx = processed.x - config.bev_x_min_m;
  const double processed_heading = std::atan2(processed.y, processed_dx);

  EXPECT_NEAR(std::hypot(processed_dx, processed.y), 0.45, 1.0e-6);
  EXPECT_NEAR(processed_heading, 45.0 * pi / 180.0, 1.0e-6);
}
