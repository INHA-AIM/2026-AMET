#include <limits>
#include <vector>

#include "amet_lidar_perception/clustering.hpp"
#include "gtest/gtest.h"

namespace
{
using amet_lidar_perception::BreakpointClustering;
using amet_lidar_perception::FilterConeCandidates;
using amet_lidar_perception::Point2D;

TEST(Clustering, GroupsNearbyAndSplitsRangeJumps)
{
  const auto clusters = BreakpointClustering(
    {1.0F, 1.04F, 1.5F, 1.53F}, -1.0, 0.1, 0.1, 0.1, 5.0);
  ASSERT_EQ(clusters.size(), 2U);
  EXPECT_EQ(clusters[0], (std::vector<std::size_t>{0U, 1U}));
  EXPECT_EQ(clusters[1], (std::vector<std::size_t>{2U, 3U}));
}

TEST(Clustering, InvalidRangesBreakClusters)
{
  const float inf = std::numeric_limits<float>::infinity();
  const auto clusters = BreakpointClustering(
    {1.0F, inf, 1.02F, 0.0F, 6.0F}, -1.0, 0.1, 0.1, 0.1, 5.0);
  ASSERT_EQ(clusters.size(), 2U);
  EXPECT_EQ(clusters[0], (std::vector<std::size_t>{0U}));
  EXPECT_EQ(clusters[1], (std::vector<std::size_t>{2U}));
}

TEST(Clustering, MergesFullScanWraparound)
{
  constexpr double kTwoPi = 6.283185307179586;
  std::vector<float> ranges(8, std::numeric_limits<float>::infinity());
  ranges[0] = 1.0F;
  ranges[1] = 1.02F;
  ranges[6] = 1.03F;
  ranges[7] = 1.01F;
  const auto clusters = BreakpointClustering(
    ranges, -3.141592653589793, kTwoPi / ranges.size(), 0.1, 0.1, 5.0);
  ASSERT_EQ(clusters.size(), 1U);
  EXPECT_EQ(clusters[0], (std::vector<std::size_t>{6U, 7U, 0U, 1U}));
}

TEST(Clustering, DoesNotMergePartialScanBoundaries)
{
  const auto clusters = BreakpointClustering(
    {1.0F, 1.02F, 2.0F, 1.01F}, -1.0, 0.5, 0.1, 0.1, 5.0);
  ASSERT_EQ(clusters.size(), 3U);
}

TEST(Clustering, HandlesEmptyAndSinglePointInputs)
{
  EXPECT_TRUE(BreakpointClustering({}, 0.0, 0.1, 0.1, 0.1, 5.0).empty());
  const auto one = BreakpointClustering({1.0F}, 0.0, 0.1, 0.1, 0.1, 5.0);
  ASSERT_EQ(one.size(), 1U);
  EXPECT_EQ(one.front(), (std::vector<std::size_t>{0U}));
}

TEST(Clustering, FiltersClustersByPhysicalWidth)
{
  const std::vector<std::vector<Point2D>> clusters{
    {Point2D{0.0, 0.0}, Point2D{0.2, 0.0}},
    {Point2D{0.0, 0.0}, Point2D{0.8, 0.0}}};
  const auto candidates = FilterConeCandidates(clusters, 0.1, 0.4);
  ASSERT_EQ(candidates.size(), 1U);
  EXPECT_NEAR(candidates.front().back().x, 0.2, 1e-9);
}
}  // namespace
