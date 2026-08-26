// 다섯 경로 중 하나를 고르는 회피의 테스트.
//
// 케이스는 실차에서 잰 기하다. 도로 반폭 0.36 m, 차 반폭 0.0975 m, 콘 안전반경
// 0.13 m. PathObstacleClearance 가 이미 콘 반경을 빼고 돌려주므로 문턱은 **차
// 반폭 + 마진**이지 반경을 다시 더한 값이 아니다 — 그렇게 두면 콘 중심에서
// 0.3575 m 를 요구하게 되고, 도로 반폭이 0.36 m 이라 어떤 선도 통과하지 못한다.
// 이탈 판정은 중심선 기준 |lateral| > 0.4125 m 라 다섯 경로(최대 |0.36|)는 모두
// 합법이고, 바퀴 하나가 경계선을 밟는 것은 이탈이 아니다.

#include <cmath>
#include <vector>

#include "Planning/lane_pick.hpp"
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
PerceivedLaneGeometry FiveLines(double centre = 0.0, double half = 0.36)
{
  PerceivedLaneGeometry lanes;
  lanes.yellow = StraightLane(centre);
  lanes.white_center = StraightLane(centre);
  lanes.white_line1 = StraightLane(centre + half / 2.0);
  lanes.white_line2 = StraightLane(centre - half / 2.0);
  lanes.white_left = StraightLane(centre + half);
  lanes.white_right = StraightLane(centre - half);
  return lanes;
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
  const auto pick = PickLane(lanes, {}, PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.source, LaneSource::kYellow);
}

TEST(LanePick, ConeOffCentreMovesToTheNearestClearLane)
{
  auto lanes = FiveLines();
  lanes.drivable_grid = WideOpenGrid();
  // 콘이 왼쪽으로 살짝 치우치면 오른쪽으로 비킨다. 반 차로(line2, y=-0.18)는
  // 여유가 0.15 m 라 최소 문턱 0.1275 는 넘지만 마진 0.06 을 얹은 0.1875 는
  // 못 넘는다 — 그래서 목적지는 확실히 비켜가는 오른쪽 경계다.
  const auto pick = PickLane(lanes, Cone(0.70, +0.10), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.source, LaneSource::kWhiteRight);
}

TEST(LanePick, ConeOnTheCentreFallsOutToABoundary)
{
  auto lanes = FiveLines();
  lanes.drivable_grid = WideOpenGrid();
  const auto pick = PickLane(lanes, Cone(0.70, 0.0), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_TRUE(pick.source == LaneSource::kWhiteLeft ||
    pick.source == LaneSource::kWhiteRight);
}

TEST(LanePick, ObstacleOffTheRoadIsIgnored)
{
  auto lanes = FiveLines();
  auto grid = WideOpenGrid();
  // 도로를 |y| <= 0.36 으로 좁히고, 콘은 그 밖에 둔다.
  for (std::size_t yi = 0; yi < grid.height; ++yi) {
    const double y = grid.y_min_m + (static_cast<double>(yi) + 0.5) * grid.resolution_m;
    if (std::abs(y) <= 0.36) continue;
    for (std::size_t xi = 0; xi < grid.width; ++xi) grid.data[yi * grid.width + xi] = 100;
  }
  lanes.drivable_grid = grid;
  const auto pick = PickLane(lanes, Cone(0.70, +0.60), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.obstacles_seen, 1U);
  EXPECT_EQ(pick.obstacles_on_road, 0U);
  EXPECT_EQ(pick.source, LaneSource::kYellow);   // 벽·관중은 진로를 바꾸지 않는다
}

TEST(LanePick, ObstacleBeyondTheHorizonIsIgnored)
{
  auto lanes = FiveLines();
  lanes.drivable_grid = WideOpenGrid();
  const auto pick = PickLane(lanes, Cone(3.00, 0.0), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.obstacles_on_road, 0U);
  EXPECT_EQ(pick.source, LaneSource::kYellow);
}

TEST(LanePick, InvalidGridKeepsEveryObstacle)
{
  // 인지가 죽었을 때 회피를 조용히 끄는 것보다 과하게 피하는 편이 낫다.
  auto lanes = FiveLines();
  lanes.drivable_grid = DrivableGrid{};
  const auto pick = PickLane(lanes, Cone(0.70, +0.10), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.obstacles_on_road, 1U);
  EXPECT_NE(pick.source, LaneSource::kYellow);
}

TEST(LanePick, NoLaneAtAllIsNotAPick)
{
  const auto pick = PickLane(PerceivedLaneGeometry{}, {}, PlanningParameters{});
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
  const auto pick = PickLane(lanes, wall, PlanningParameters{});
  ASSERT_TRUE(pick.valid);   // 멈추는 것보다 스쳐 지나는 편이 낫다
}

TEST(LanePick, ClearanceSubtractsTheObstacleRadius)
{
  const auto path = StraightLane(0.0).path;
  const auto clearance = PathObstacleClearance(path, Cone(0.70, 0.30, 0.13));
  EXPECT_NEAR(clearance, 0.30 - 0.13, 1.0e-6);
  // 문턱은 차 반폭 + 마진이지 콘 반경을 다시 더한 값이 아니다.
  EXPECT_LT(c_LANE_PICK_CLEARANCE_M, 0.195 / 2.0 + 0.05);
}

TEST(LanePick, ClearanceUsesSegmentsNotJustVertices)
{
  // 경로점 간격이 0.10 m 이므로, 꼭짓점만 보면 그 사이의 콘을 놓친다.
  PlanningLane lane;
  lane.path = {Point2D{0.0, 0.0}, Point2D{1.0, 0.0}};
  const auto clearance = PathObstacleClearance(lane.path, Cone(0.50, 0.05, 0.0));
  EXPECT_NEAR(clearance, 0.05, 1.0e-6);
}

TEST(LanePick, AvoidMarginPrefersALaneThatDefinitelyClears)
{
  auto lanes = FiveLines();
  lanes.drivable_grid = WideOpenGrid();
  // 중앙에서 딱 문턱만큼 떨어진 콘. 마진이 없으면 중앙선이 "통과"로 판정돼
  // 그대로 스쳐 지나간다 — 실차에서 첫 콘을 스친 것이 이 경우다.
  const auto cone = Cone(0.70, c_LANE_PICK_CLEARANCE_M + 0.13 + 0.01);
  PlanningParameters loose;
  loose.avoid_margin_m = 0.0;
  EXPECT_EQ(PickLane(lanes, cone, loose).source, LaneSource::kYellow);
  PlanningParameters tight = loose;
  tight.avoid_margin_m = 0.06;
  EXPECT_NE(PickLane(lanes, cone, tight).source, LaneSource::kYellow);
}
