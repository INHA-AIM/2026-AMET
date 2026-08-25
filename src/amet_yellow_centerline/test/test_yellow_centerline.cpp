#include <cmath>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

#include "amet_yellow_centerline/yellow_centerline.hpp"

namespace
{

cv::Point project_ground_point(
  const amet_yellow_centerline::YellowCenterlineConfig & config,
  double x,
  double y)
{
  const double pi = 3.14159265358979323846;
  const double focal = static_cast<double>(config.image_width) /
    (2.0 * std::tan(config.horizontal_fov_rad / 2.0));
  const double pitch = config.camera_pitch_down_deg * pi / 180.0;
  const double sine = std::sin(pitch);
  const double cosine = std::cos(pitch);
  const double delta_x = x - config.camera_x_m;
  const double delta_y = y - config.camera_y_m;
  const double delta_z = -config.camera_z_m;
  const double optical_x = -delta_y;
  const double optical_y = -sine * delta_x - cosine * delta_z;
  const double optical_z = cosine * delta_x - sine * delta_z;
  return {
    cvRound(focal * optical_x / optical_z + config.image_width / 2.0),
    cvRound(focal * optical_y / optical_z + config.image_height / 2.0),
  };
}

}  // namespace

TEST(YellowCenterline, EmptyFrameProducesInvalidResult)
{
  amet_yellow_centerline::YellowCenterline detector;
  const cv::Mat frame = cv::Mat::zeros(360, 480, CV_8UC3);
  const auto result = detector.process(frame, 7U);
  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(result.path.empty());
  EXPECT_EQ(result.frame_sequence, 7U);
}

TEST(YellowCenterline, StraightYellowDashesProduceMetricPath)
{
  amet_yellow_centerline::YellowCenterlineConfig config;
  amet_yellow_centerline::YellowCenterline detector(config);
  cv::Mat frame = cv::Mat::zeros(
    config.image_height, config.image_width, CV_8UC3);

  for (const double x : {0.25, 0.40, 0.55, 0.70, 0.85}) {
    cv::circle(
      frame,
      project_ground_point(config, x, 0.0),
      4,
      cv::Scalar(0, 100, 255),
      cv::FILLED,
      cv::LINE_8);
  }

  const auto result = detector.process(frame, 8U);
  ASSERT_TRUE(result.valid);
  ASSERT_GE(result.path.size(), 2U);
  EXPECT_FALSE(result.has_corner);
  EXPECT_NEAR(result.heading_rad, 0.0, 0.05);
  EXPECT_GT(result.path.back().x, result.path.front().x);
  EXPECT_NEAR(result.path.front().y, 0.0, 0.03);
}
