#include <gtest/gtest.h>

#include <opencv2/imgproc.hpp>

#include "amet_won/road_bev.hpp"

TEST(RoadBevProcessor, ProducesMetricRowsFromImageMask)
{
  amet_won::RoadBevConfig config;
  config.minimum_road_width_m = 0.05;
  amet_won::RoadBevProcessor processor(config);
  cv::Mat mask = cv::Mat::zeros(config.image_height, config.image_width, CV_8UC1);
  const cv::Point polygon[] = {
    {220, 130}, {260, 130}, {470, 359}, {10, 359},
  };
  cv::fillConvexPoly(mask, polygon, 4, cv::Scalar(255));

  const amet_won::RoadBevResult result = processor.process(mask);
  EXPECT_TRUE(result.valid);
  EXPECT_FALSE(result.rows.empty());
  EXPECT_EQ(result.drivable_bev.cols, 200);
  EXPECT_EQ(result.drivable_bev.rows, 370);
  for (const amet_won::RoadRowSample & row : result.rows) {
    EXPECT_GT(row.left.y, row.right.y);
    EXPECT_GE(row.left.x, config.bev_x_min_m);
    EXPECT_LE(row.left.x, config.bev_x_max_m);
  }
}

TEST(RoadBevProcessor, IgnoresDisconnectedRemoteIsland)
{
  amet_won::RoadBevConfig config;
  config.minimum_road_width_m = 0.05;
  amet_won::RoadBevProcessor processor(config);
  cv::Mat mask = cv::Mat::zeros(config.image_height, config.image_width, CV_8UC1);
  cv::rectangle(mask, cv::Rect(120, 210, 240, 150), cv::Scalar(255), cv::FILLED);
  cv::rectangle(mask, cv::Rect(10, 90, 50, 50), cv::Scalar(255), cv::FILLED);

  const amet_won::RoadBevResult result = processor.process(mask);
  EXPECT_EQ(result.connected_road_mask.at<unsigned char>(100, 20), 0U);
  EXPECT_EQ(result.connected_road_mask.at<unsigned char>(300, 240), 255U);
}
