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
  // 못 넘는다 — 그래서 목적지는 확실히 비켜가는 오른쪽 경계다. 경유는 memory 를
  // 줄 때만 걸리므로 여기서는 목적지가 바로 나온다.
  const auto pick = PickLane(lanes, Cone(0.70, +0.10), PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_EQ(pick.source, LaneSource::kWhiteRight);
  EXPECT_LT(LaneStep(pick.source), 0);   // 콘 반대편으로 갔다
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

// ==================== 한 칸씩 경유하는 전환 ====================

TEST(LanePick, LadderPutsRightSideNegative)
{
  EXPECT_EQ(LaneStep(LaneSource::kWhiteRight), -2);
  EXPECT_EQ(LaneStep(LaneSource::kWhiteLine2), -1);
  EXPECT_EQ(LaneStep(LaneSource::kYellow), 0);
  EXPECT_EQ(LaneStep(LaneSource::kWhiteCenter), 0);
  EXPECT_EQ(LaneStep(LaneSource::kWhiteLine1), +1);
  EXPECT_EQ(LaneStep(LaneSource::kWhiteLeft), +2);
}

TEST(LanePick, HoldTimeFallsWithSpeed)
{
  // 한 칸 0.18 m 를 20 deg 조향으로 옮겨가는 데 걸리는 시간. 빠를수록 짧다.
  EXPECT_NEAR(LaneHoldSeconds(0.30), 0.526 / 0.30, 1.0e-6);
  EXPECT_LT(LaneHoldSeconds(0.60), LaneHoldSeconds(0.30));
  EXPECT_LE(LaneHoldSeconds(5.00), c_LANE_PICK_HOLD_MAX_SEC);
  EXPECT_GE(LaneHoldSeconds(5.00), c_LANE_PICK_HOLD_MIN_SEC);
  EXPECT_EQ(LaneHoldSeconds(0.30, 0.0), 0.0);   // 배율 0 이면 경유 없음
}

TEST(LanePick, TwoStepMoveGoesThroughTheAdjacentLane)
{
  auto lanes = FiveLines();
  lanes.drivable_grid = WideOpenGrid();
  PlanningParameters parameters;
  parameters.corner_inside_deg = 0.0;   // 코너 편향을 빼고 전환만 본다
  LanePickMemory memory;
  memory.held = LaneSource::kYellow;
  memory.held_for_sec = 10.0;           // 직선 주행으로 이미 오래 점유했다

  // 왼쪽으로 치우친 콘. 목적지는 오른쪽 경계(-2)지만 경유 칸 line2(-1) 자체는
  // 최소 여유를 넘으므로 거기 머물 수 있다 — 한 번에 두 칸을 뛰지 않는다.
  const auto cone = Cone(0.70, +0.10);
  const auto first = PickLane(lanes, cone, parameters, &memory, 1.0 / 15.0, 0.30);
  ASSERT_TRUE(first.valid);
  EXPECT_EQ(LaneStep(first.source), -1);    // line2 를 경유
  EXPECT_EQ(LaneStep(first.desired), -2);   // 목적지는 오른쪽 경계

  // 점유 시간을 채우기 전에는 더 가지 않는다.
  const auto second = PickLane(lanes, cone, parameters, &memory, 1.0 / 15.0, 0.30);
  EXPECT_EQ(second.source, first.source);
  EXPECT_TRUE(second.holding);

  // 채우고 나면 목적지로 간다.
  memory.held_for_sec = LaneHoldSeconds(0.30) + 0.1;
  const auto third = PickLane(lanes, cone, parameters, &memory, 1.0 / 15.0, 0.30);
  EXPECT_EQ(LaneStep(third.source), -2);
}

TEST(LanePick, DangerOnTheHeldLaneBeatsTheHoldTime)
{
  // 지금 칸이 위험하면 점유 시간을 기다리지 않는다. 안전이 조향감을 이긴다.
  auto lanes = FiveLines();
  lanes.drivable_grid = WideOpenGrid();
  PlanningParameters parameters;
  parameters.corner_inside_deg = 0.0;
  LanePickMemory memory;
  memory.held = LaneSource::kYellow;
  memory.held_for_sec = 0.0;            // 방금 도착했다
  const auto pick = PickLane(lanes, Cone(0.70, 0.0), parameters, &memory, 1.0 / 15.0, 0.30);
  ASSERT_TRUE(pick.valid);
  EXPECT_FALSE(pick.holding);
  EXPECT_NE(pick.source, LaneSource::kYellow);
}

// ==================== 코너 안쪽 ====================

TEST(LanePick, TurnDegreesIsTheChordBearing)
{
  PlanningLane straight = StraightLane(0.0);
  EXPECT_NEAR(CorridorTurnDegrees(straight.path), 0.0, 1.0e-6);
  // 왼쪽으로 굽는 경로는 양수.
  PlanningLane left;
  for (int index = 0; index <= 10; ++index) {
    const double x = 0.20 + 0.10 * index;
    left.path.push_back(Point2D{x, 0.30 * (x - 0.20) * (x - 0.20)});
  }
  EXPECT_GT(CorridorTurnDegrees(left.path), 0.0);
}

// 왼쪽으로 90도 꺾이는 코리도. 반경 0.5 m 원호를 0.05 m 간격으로 표본한다 —
// 실제 코리도 경로점 간격(0.10 m)과 같은 자릿수이고, 90도 코너에서 인지가
// 내주는 곡선의 모양이다.
PlanningLane QuarterTurnLane(double straight_m = 0.0, double radius_m = 0.50)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  double x = 0.20;
  for (double s = 0.0; s < straight_m - 1.0e-9; s += 0.05) {
    lane.path.push_back(Point2D{x + s, 0.0});
  }
  x += straight_m;
  for (int index = 0; index <= 16; ++index) {
    const double angle = (M_PI / 2.0) * static_cast<double>(index) / 16.0;
    lane.path.push_back(Point2D{
        x + radius_m * std::sin(angle),
        radius_m * (1.0 - std::cos(angle))});
  }
  return lane;
}

TEST(LanePick, CornerDistanceIsNegativeOnAStraight)
{
  // 직선에는 코너가 없다. 음수는 "이 프레임에 코너 없음"을 뜻한다.
  EXPECT_LT(CorridorCornerDistance(StraightLane(0.0).path, 20.0), 0.0);
  // 점이 모자라거나 문턱이 0 이하면 판정하지 않는다.
  EXPECT_LT(CorridorCornerDistance({}, 20.0), 0.0);
  EXPECT_LT(CorridorCornerDistance(QuarterTurnLane().path, 0.0), 0.0);
}

TEST(LanePick, CornerDistanceGrowsWithTheStraightBeforeTheCorner)
{
  // 코너가 바로 앞이면 거리가 짧고, 앞에 직선이 붙으면 그만큼 멀어진다.
  const double near_m = CorridorCornerDistance(QuarterTurnLane(0.0).path, 20.0);
  const double far_m = CorridorCornerDistance(QuarterTurnLane(0.40).path, 20.0);
  ASSERT_GT(near_m, 0.0);
  ASSERT_GT(far_m, 0.0);
  EXPECT_GT(far_m, near_m + 0.30);
  // 호길이이므로 경로 전체 길이를 넘지 않는다.
  EXPECT_LT(near_m, 1.60);
}

TEST(LanePick, CornerReachesControlOnWhiteLanesToo)
{
  // 회귀 방지: 예전에는 흰 선을 고르면 has_corner 를 지웠고, 인지도 그 값을
  // 채우지 않아 코너 감속과 코너 lookahead 가 한 번도 걸리지 않았다.
  PerceivedLaneGeometry lanes;
  lanes.yellow = PlanningLane{};              // 노란선 없음 -> 흰 선을 고른다
  lanes.white_center = QuarterTurnLane();
  lanes.white_line1 = QuarterTurnLane();
  lanes.white_line2 = QuarterTurnLane();
  lanes.white_left = QuarterTurnLane();
  lanes.white_right = QuarterTurnLane();

  const auto pick = PickLane(lanes, {}, PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  ASSERT_NE(pick.source, LaneSource::kYellow);
  EXPECT_TRUE(pick.lane.has_corner);
  EXPECT_GT(pick.lane.distance_to_corner_m, 0.0);
  EXPECT_NEAR(pick.lane.distance_to_corner_m, pick.corner_distance_m, 1.0e-9);
}

TEST(LanePick, StraightWhiteLaneReportsNoCorner)
{
  PerceivedLaneGeometry lanes = FiveLines();
  lanes.yellow = PlanningLane{};
  const auto pick = PickLane(lanes, {}, PlanningParameters{});
  ASSERT_TRUE(pick.valid);
  EXPECT_FALSE(pick.lane.has_corner);
  EXPECT_DOUBLE_EQ(pick.lane.distance_to_corner_m, 0.0);
}

TEST(LanePick, CornerTargetAimsInsideAndScalesWithSeverity)
{
  EXPECT_EQ(CornerTargetStep(5.0, 20.0), 0);      // 직선
  EXPECT_EQ(CornerTargetStep(+25.0, 20.0), +1);   // 왼쪽 코너 -> 안쪽은 왼쪽
  EXPECT_EQ(CornerTargetStep(-25.0, 20.0), -1);   // 오른쪽 코너
  EXPECT_EQ(CornerTargetStep(+50.0, 20.0), +2);   // 급코너는 두 칸
  EXPECT_EQ(CornerTargetStep(+50.0, 0.0), 0);     // 임계 0 이면 꺼진다
}

TEST(LanePick, AvoidMarginPrefersALaneThatDefinitelyClears)
{
  auto lanes = FiveLines();
  lanes.drivable_grid = WideOpenGrid();
  // 중앙에서 딱 문턱만큼 떨어진 콘. 마진이 없으면 중앙선이 "통과"로 판정돼
  // 그대로 스쳐 지나간다 — 실차에서 첫 콘을 스친 것이 이 경우다.
  const auto cone = Cone(0.70, c_LANE_PICK_CLEARANCE_M + 0.13 + 0.01);
  PlanningParameters loose;
  loose.corner_inside_deg = 0.0;
  loose.avoid_margin_m = 0.0;
  EXPECT_EQ(PickLane(lanes, cone, loose).source, LaneSource::kYellow);
  PlanningParameters tight = loose;
  tight.avoid_margin_m = 0.06;
  EXPECT_NE(PickLane(lanes, cone, tight).source, LaneSource::kYellow);
}

TEST(LanePick, FarObstaclesSurviveAnUntrustedMask)
{
  // BEV 에서 10 cm 는 1.5 m 밖이면 1.6 픽셀이다. 그 거리의 "도로 아님" 판정은
  // 경계가 한 픽셀 흔들린 것일 수 있으므로 장애물을 버리지 않는다.
  auto grid = WideOpenGrid();
  grid.data.assign(grid.data.size(), 100);       // 전부 "도로 아님"
  const auto near = KeepObstaclesOnRoad(Cone(0.50, 0.0), grid);
  const auto far = KeepObstaclesOnRoad(Cone(c_LANE_PICK_MASK_TRUST_M + 0.2, 0.0), grid);
  EXPECT_TRUE(near.empty());                     // 가까운 곳의 마스크는 믿는다
  EXPECT_EQ(far.size(), 1U);                     // 먼 곳은 못 믿는다
}
