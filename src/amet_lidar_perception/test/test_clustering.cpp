#include <limits>
#include <vector>

#include "amet_lidar_perception/clustering.hpp"
#include "gtest/gtest.h"

namespace
{
using amet_lidar_perception::BreakpointClustering;

TEST(Clustering, GroupsNearbyAndSplitsRangeJumps)
{
  const auto clusters = BreakpointClustering(
    {1.0F, 1.04F, 1.5F, 1.53F}, -1.0, 0.1, 0.1, 0.1, 5.0);
  ASSERT_EQ(clusters.size(), 2U);
  EXPECT_EQ(clusters[0], (std::vector<std::size_t>{0U, 1U}));
  EXPECT_EQ(clusters[1], (std::vector<std::size_t>{2U, 3U}));
}

TEST(Clustering, ExcludesInvalidRangesBeforeGrouping)
{
  const float inf = std::numeric_limits<float>::infinity();
  const auto clusters = BreakpointClustering(
    {1.0F, inf, 1.02F, 0.0F, 6.0F}, -1.0, 0.1, 0.1, 0.1, 5.0);
  ASSERT_EQ(clusters.size(), 1U);
  EXPECT_EQ(clusters[0], (std::vector<std::size_t>{0U, 2U}));
}

TEST(Clustering, MergesFullScanWraparound)
{
  constexpr double kTwoPi = 6.283185307179586;
  std::vector<float> ranges(8, 2.0F);
  ranges[0] = 1.0F;
  ranges[1] = 1.02F;
  ranges[6] = 1.03F;
  ranges[7] = 1.01F;
  const auto clusters = BreakpointClustering(
    ranges, -3.141592653589793, kTwoPi / ranges.size(), 0.1, 0.1, 5.0);
  ASSERT_EQ(clusters.size(), 2U);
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

TEST(Clustering, IsStatelessForRepeatedInput)
{
  const std::vector<float> ranges{1.0F, 1.02F, 1.5F};
  EXPECT_EQ(
    BreakpointClustering(ranges, -1.0, 0.1, 0.1, 0.1, 5.0),
    BreakpointClustering(ranges, -1.0, 0.1, 0.1, 0.1, 5.0));
}
}  // namespace
