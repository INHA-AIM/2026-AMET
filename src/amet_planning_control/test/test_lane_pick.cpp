// 다섯 경로 중 하나를 고르는 회피의 테스트.
//
// 케이스는 실차에서 잰 기하다. 도로 반폭 0.36 m, 차 반폭 0.0975 m, 콘 안전반경
// 0.14 m. PathObstacleClearance 가 이미 콘 반경을 빼고 돌려주므로 문턱은 **차
// 반폭 + 마진**이지 반경을 다시 더한 값이 아니다 — 그렇게 두면 콘 중심에서
// 0.3575 m 를 요구하게 되고, 도로 반폭이 0.36 m 이라 어떤 선도 통과하지 못한다.
// 이탈 판정은 중심선 기준 |lateral| > 0.4125 m 라 다섯 경로(최대 |0.36|)는 모두
// 합법이고, 바퀴 하나가 경계선을 밟는 것은 이탈이 아니다.

#include <cmath>
#include <vector>

#include "Planning/lane_pick.hpp"
#include "Planning/path_conditioner.hpp"
#include "gtest/gtest.h"

namespace
{

PlanningLane StraightLane(double y, double from = 0.20, double to = 1.20)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  lane.heading_rad = 0.0;
  for (int index = 0; index <= 10; ++index) {
    const double t = static_cast<double>(index) / 10.0;
    lane.path.push_back(Point2D{from + t * (to - from), y});
  }
  return lane;
}

// 코리도가 내는 것과 같은 다섯 경로: 한 곡선의 평행 이동.
PerceivedTrackGeometry FiveLines(double centre = 0.0, double half = 0.36)
{
  PerceivedTrackGeometry lanes;
  lanes.track_center = StraightLane(centre);
  lanes.left_lane_center = StraightLane(centre + half / 2.0);
  lanes.right_lane_center = StraightLane(centre - half / 2.0);
  lanes.left_track_boundary = StraightLane(centre + half);
  lanes.right_track_boundary = StraightLane(centre - half);
  TrackConditionReport report;
  return ConditionTrackPaths(
    lanes, PlanningParameters{}, PathConditionerParameters{}, report);
}

DrivableGrid WideOpenGrid()
{
  DrivableGrid grid;
  grid.resolution_m = 0.01;
  grid.x_min_m = 0.0;
  grid.y_min_m = -0.85;
  grid.width = 200;      // x cells
  grid.height = 170;     // y cells
  grid.data.assign(grid.width * grid.height, 0);   // 0 = drivable
  return grid;
}

std::vector<Obstacle2D> Cone(double x, double y, double radius = 0.13)
{
  return {Obstacle2D{0U, x, y, radius}};
}

}  // namespace

TEST(LanePick, EmptyRoadFollowsTheCentre)
{
  const auto lanes = FiveLines();
  const auto pick = PickTrackPath(lanes, {}, PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.role, TrackPathRole::kTrackCenter);
}

TEST(LanePick, ConeOffCentreMovesToTheNearestClearRightSidePath)
{
  auto lanes = FiveLines();
  lanes.drivable_grid = WideOpenGrid();
  // 콘이 왼쪽으로 치우치면 실제 footprint 검사를 통과하는 가장 가까운
  // 오른쪽 후보를 쓴다. 차로 중심이 부족하면 21점 비상 한계가 선택된다.
  const auto pick = PickTrackPath(lanes, Cone(1.10, +0.10), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_TRUE(pick.role == TrackPathRole::kRightLaneCenter ||
    pick.role == TrackPathRole::kRightEmergencyLimit);
  ASSERT_EQ(pick.lane.path.size(), 21U);
  EXPECT_DOUBLE_EQ(pick.lane.path.front().x, 0.0);
  EXPECT_DOUBLE_EQ(pick.lane.path.front().y, 0.0);
}

TEST(LanePick, EmergencyLimitsAreVehicleAnchoredTwentyOnePointCandidates)
{
  auto lanes = FiveLines();
  lanes.drivable_grid = WideOpenGrid();
  const auto pick = PickTrackPath(lanes, {}, PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  std::size_t emergency_count = 0U;
  for (const auto & candidate : pick.candidates) {
    if (candidate.role != TrackPathRole::kLeftEmergencyLimit &&
      candidate.role != TrackPathRole::kRightEmergencyLimit) {continue;}
    ++emergency_count;
    ASSERT_EQ(candidate.lane.path.size(), 21U);
    EXPECT_DOUBLE_EQ(candidate.lane.path.front().x, 0.0);
    EXPECT_DOUBLE_EQ(candidate.lane.path.front().y, 0.0);
    EXPECT_GT(std::abs(candidate.lane.path.back().y), 0.18);
    EXPECT_LE(std::abs(candidate.lane.path.back().y), 0.36 - 0.0975 + 1.0e-6);
  }
  EXPECT_EQ(emergency_count, 2U);
}

TEST(LanePick, ObstacleOffTheRoadIsIgnored)
{
  auto lanes = FiveLines();
  auto grid = WideOpenGrid();
  // 도로를 |y| <= 0.36 으로 좁히고, 콘은 그 밖에 둔다.
  for (std::size_t yi = 0; yi < grid.height; ++yi) {
    const double y = grid.y_min_m + (static_cast<double>(yi) + 0.5) * grid.resolution_m;
    if (std::abs(y) <= 0.36) {continue;}
    for (std::size_t xi = 0; xi < grid.width; ++xi) {
      grid.data[yi * grid.width + xi] = 100;
    }
  }
  lanes.drivable_grid = grid;
  const auto pick = PickTrackPath(lanes, Cone(0.70, +0.60), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.obstacles_seen, 1U);
  EXPECT_EQ(pick.obstacles_on_road, 0U);
  EXPECT_EQ(pick.role, TrackPathRole::kTrackCenter);   // 벽·관중은 진로를 바꾸지 않는다
}

TEST(LanePick, SemanticConeHoleCannotHideAnObstacleInsideTrackBoundaries)
{
  auto lanes = FiveLines();
  auto grid = WideOpenGrid();
  const double x = 0.70;
  const double y = 0.10;
  const auto xi = static_cast<std::size_t>((x - grid.x_min_m) / grid.resolution_m);
  const auto yi = static_cast<std::size_t>((y - grid.y_min_m) / grid.resolution_m);
  grid.data[yi * grid.width + xi] = 100;  // 콘을 road가 아닌 것으로 잘 분할한 셀
  lanes.drivable_grid = grid;

  const auto pick = PickTrackPath(lanes, Cone(x, y), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.obstacles_on_road, 1U);
  EXPECT_NE(pick.role, TrackPathRole::kTrackCenter);
}

TEST(LanePick, GridFallbackLooksAroundAClassifiedConeHole)
{
  auto lanes = FiveLines();
  lanes.left_track_boundary = PlanningLane{};
  lanes.right_track_boundary = PlanningLane{};
  auto grid = WideOpenGrid();
  const double x = 0.70;
  const double y = 0.10;
  const auto xi = static_cast<std::size_t>((x - grid.x_min_m) / grid.resolution_m);
  const auto yi = static_cast<std::size_t>((y - grid.y_min_m) / grid.resolution_m);
  grid.data[yi * grid.width + xi] = 100;
  lanes.drivable_grid = grid;

  const auto pick = PickTrackPath(lanes, Cone(x, y), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.obstacles_on_road, 1U);
  EXPECT_NE(pick.role, TrackPathRole::kTrackCenter);
}

TEST(LanePick, GridFallbackRejectsAConfirmedSolidNonDrivableArea)
{
  auto lanes = FiveLines();
  lanes.left_track_boundary = PlanningLane{};
  lanes.right_track_boundary = PlanningLane{};
  auto grid = WideOpenGrid();
  grid.data.assign(grid.width * grid.height, 100);
  lanes.drivable_grid = grid;

  const auto pick = PickTrackPath(lanes, Cone(0.70, 0.10), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.obstacles_on_road, 0U);
  EXPECT_EQ(pick.role, TrackPathRole::kTrackCenter);
}

TEST(LanePick, BoundaryOutsideAloneCannotDiscardFrontLidarObstacle)
{
  auto lanes = FiveLines();
  auto grid = WideOpenGrid();
  grid.data.assign(grid.width * grid.height, -1);
  lanes.drivable_grid = grid;
  const auto pick = PickTrackPath(lanes, Cone(0.70, 0.60), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.obstacles_on_road, 1U);
}

TEST(LanePick, ObstacleBeyondTheHorizonIsIgnored)
{
  auto lanes = FiveLines();
  lanes.drivable_grid = WideOpenGrid();
  const auto pick = PickTrackPath(lanes, Cone(3.00, 0.0), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.obstacles_on_road, 0U);
  EXPECT_EQ(pick.role, TrackPathRole::kTrackCenter);
}

TEST(LanePick, InvalidGridKeepsEveryObstacle)
{
  // 인지가 죽었을 때 회피를 조용히 끄는 것보다 과하게 피하는 편이 낫다.
  auto lanes = FiveLines();
  lanes.drivable_grid = DrivableGrid{};
  const auto pick = PickTrackPath(lanes, Cone(0.70, +0.10), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.obstacles_on_road, 1U);
  EXPECT_NE(pick.role, TrackPathRole::kTrackCenter);
}

TEST(LanePick, UnknownGridCellKeepsTheObstacle)
{
  auto lanes = FiveLines();
  auto grid = WideOpenGrid();
  grid.data.assign(grid.width * grid.height, -1);  // camera-unseen, not off-road
  lanes.drivable_grid = grid;
  const auto pick = PickTrackPath(lanes, Cone(0.70, +0.10), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.obstacles_on_road, 1U);
  EXPECT_NE(pick.role, TrackPathRole::kTrackCenter);
}

TEST(LanePick, KeepsConeUntilTwentyCentimetresBehindBaseLink)
{
  auto lanes = FiveLines();
  lanes.drivable_grid = WideOpenGrid();
  const auto just_behind = PickTrackPath(lanes, Cone(-0.10, 0.0, 0.20), PlanningParameters{});
  EXPECT_EQ(just_behind.obstacles_on_road, 1U);
  const auto passed = PickTrackPath(lanes, Cone(-0.21, 0.0, 0.20), PlanningParameters{});
  EXPECT_EQ(passed.obstacles_on_road, 0U);
}

TEST(LanePick, NoLaneAtAllIsNotAPick)
{
  const auto pick = PickTrackPath(PerceivedTrackGeometry{}, {}, PlanningParameters{});
  EXPECT_FALSE(pick.valid);
}

TEST(LanePick, PicksLeastBadWhenNothingIsClear)
{
  auto lanes = FiveLines();
  lanes.drivable_grid = WideOpenGrid();
  // 도로를 가로지르는 넓은 장애물: 어느 선도 여유를 못 낸다.
  std::vector<Obstacle2D> wall;
  for (int index = -4; index <= 4; ++index) {
    wall.push_back(Obstacle2D{static_cast<std::size_t>(index + 4), 0.70,
        0.09 * index, 0.13});
  }
  const auto pick = PickTrackPath(lanes, wall, PlanningParameters{});
  ASSERT_TRUE(pick.valid);   // 멈추는 것보다 스쳐 지나는 편이 낫다
}

TEST(LanePick, ClearanceSubtractsTheObstacleRadius)
{
  const auto path = StraightLane(0.0).path;
  const auto clearance = PathObstacleClearance(path, Cone(0.70, 0.30, 0.13));
  EXPECT_NEAR(clearance, 0.30 - 0.13, 1.0e-6);
  // 문턱은 차 반폭 + 마진이지 콘 반경을 다시 더한 값이 아니다.
  PlanningParameters parameters;
  EXPECT_DOUBLE_EQ(RequiredPathClearance(parameters), 0.0975 + 0.03);
}

TEST(LanePick, ClearanceUsesSegmentsNotJustVertices)
{
  // 경로점 간격이 0.10 m 이므로, 꼭짓점만 보면 그 사이의 콘을 놓친다.
  PlanningLane lane;
  lane.path = {Point2D{0.0, 0.0}, Point2D{1.0, 0.0}};
  const auto clearance = PathObstacleClearance(lane.path, Cone(0.50, 0.05, 0.0));
  EXPECT_NEAR(clearance, 0.05, 1.0e-6);
}
