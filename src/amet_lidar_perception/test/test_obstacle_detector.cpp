#include <vector>

#include "amet_lidar_perception/obstacle_detector.hpp"
#include "gtest/gtest.h"

namespace
{
using amet_lidar_perception::DetectObstacles;
using amet_lidar_perception::FilterObstacleCandidates;
using amet_lidar_perception::FilterByCameraConfirmation;
using amet_lidar_perception::Point2D;

TEST(ObstacleDetector, FiltersByPointCountAndWidth)
{
  const std::vector<std::vector<Point2D>> clusters{
    {Point2D{1.0, 0.0}, Point2D{1.1, 0.0}},
    {Point2D{1.0, 0.0}, Point2D{1.1, 0.0}, Point2D{1.2, 0.0}},
    {Point2D{1.0, 0.0}, Point2D{1.4, 0.0}, Point2D{1.8, 0.0}}};
  const auto candidates = FilterObstacleCandidates(clusters, 0.1, 0.4, 3U, 100U);
  ASSERT_EQ(candidates.size(), 1U);
  EXPECT_EQ(candidates.front().size(), 3U);
}

TEST(ObstacleDetector, FiltersOutClustersAboveMaxPoints)
{
  const std::vector<std::vector<Point2D>> clusters{
    {Point2D{1.0, 0.0}, Point2D{1.1, 0.0}, Point2D{1.2, 0.0}},
    {Point2D{1.0, 0.0}, Point2D{1.05, 0.0}, Point2D{1.1, 0.0}, Point2D{1.15, 0.0}}};
  const auto candidates = FilterObstacleCandidates(clusters, 0.1, 0.4, 3U, 3U);
  ASSERT_EQ(candidates.size(), 1U);
  EXPECT_EQ(candidates.front().size(), 3U);
}

TEST(ObstacleDetector, ReturnsCorrectedCenterAndSafetyRadius)
{
  const std::vector<std::vector<Point2D>> clusters{{
    Point2D{1.0, 0.0}, Point2D{1.1, 0.05}, Point2D{1.2, 0.0}}};
  const auto obstacles = DetectObstacles(
    clusters, Point2D{0.0, 0.0}, 0.12, 0.22, 0.1, 0.4, 3U, 100U);
  ASSERT_EQ(obstacles.size(), 1U);
  EXPECT_NEAR(obstacles.front().x, 1.12, 1e-9);
  EXPECT_NEAR(obstacles.front().y, 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(obstacles.front().radius, 0.22);
}

TEST(ObstacleDetector, HandlesEmptyInput)
{
  EXPECT_TRUE(DetectObstacles({}, Point2D{}, 0.12, 0.22, 0.1, 0.4, 3U, 100U).empty());
}

TEST(ObstacleDetector, IsStatelessForRepeatedInput)
{
  const std::vector<std::vector<Point2D>> clusters{{
    Point2D{1.0, 0.0}, Point2D{1.1, 0.05}, Point2D{1.2, 0.0}}};
  const auto first = DetectObstacles(clusters, Point2D{}, 0.12, 0.22, 0.1, 0.4, 3U, 100U);
  const auto second = DetectObstacles(clusters, Point2D{}, 0.12, 0.22, 0.1, 0.4, 3U, 100U);
  ASSERT_EQ(first.size(), second.size());
  ASSERT_EQ(first.size(), 1U);
  EXPECT_DOUBLE_EQ(first.front().x, second.front().x);
  EXPECT_DOUBLE_EQ(first.front().y, second.front().y);
  EXPECT_DOUBLE_EQ(first.front().radius, second.front().radius);
}

TEST(ObstacleDetector, CameraConfirmationKeepsLidarGeometry)
{
  const std::vector<amet_lidar_perception::DetectedObstacle> lidar{
    {1.0, 0.1, 0.17}, {2.0, -0.5, 0.17}};
  const std::vector<amet_lidar_perception::DetectedObstacle> camera{
    {1.15, 0.12, 0.30}};
  const auto confirmed = FilterByCameraConfirmation(lidar, camera, 0.25);
  ASSERT_EQ(confirmed.size(), 1U);
  EXPECT_DOUBLE_EQ(confirmed.front().x, 1.0);
  EXPECT_DOUBLE_EQ(confirmed.front().y, 0.1);
  EXPECT_DOUBLE_EQ(confirmed.front().radius, 0.17);
}

TEST(ObstacleDetector, CameraConfirmationIsOneToOne)
{
  const std::vector<amet_lidar_perception::DetectedObstacle> lidar{
    {1.0, 0.0, 0.17}, {1.1, 0.0, 0.17}};
  const std::vector<amet_lidar_perception::DetectedObstacle> camera{{1.05, 0.0, 0.17}};
  EXPECT_EQ(FilterByCameraConfirmation(lidar, camera, 0.2).size(), 1U);
}

TEST(ObstacleDetector, CameraConfirmationRejectsOutsideDistance)
{
  const std::vector<amet_lidar_perception::DetectedObstacle> lidar{{1.0, 0.0, 0.17}};
  const std::vector<amet_lidar_perception::DetectedObstacle> camera{{1.31, 0.0, 0.17}};
  EXPECT_TRUE(FilterByCameraConfirmation(lidar, camera, 0.3).empty());
}
}  // namespace
