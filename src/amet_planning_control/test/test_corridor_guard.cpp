// 코리도 거르기와 기억, 그리고 동적 속도.
//
// 기준은 08-26 bag 실측이다. 직각처럼 꺾인 코리도는 급한 코너가 아니라 인지
// 오류였다 — 시사한 회전이 120~180 deg 인데 실제로는 33 deg 만 돌았고, 그것은
// 45~60 deg 그룹(45.2 deg)보다도 작았다.

#include <cmath>

#include "Control/speed_governor.hpp"
#include "Planning/corridor_guard.hpp"
#include "gtest/gtest.h"

namespace
{

PlanningLane Straight(double y, double to = 1.20)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  for (int index = 0; index <= 10; ++index) {
    lane.path.push_back(Point2D{0.20 + 0.1 * index * (to - 0.20) / 1.0, y});
  }
  return lane;
}

// 시작 접선이 +x 이고 끝점 방위각이 bearing 인 짧은 경로. 실현 불가능한
// 코리도를 흉내낸다.
PlanningLane Bent(double bearing_deg, double length = 0.50)
{
  PlanningLane lane;
  lane.valid = true;
  lane.confidence = 1.0;
  const double radians = bearing_deg * M_PI / 180.0;
  for (int index = 0; index <= 10; ++index) {
    const double t = length * index / 10.0;
    lane.path.push_back(Point2D{0.20 + t * std::cos(radians), t * std::sin(radians)});
  }
  return lane;
}

PerceivedLaneGeometry Geometry(const PlanningLane & centre, double half = 0.36)
{
  PerceivedLaneGeometry lanes;
  lanes.yellow = centre;
  lanes.white_left = Straight(+half);
  lanes.white_right = Straight(-half);
  return lanes;
}

}  // namespace

TEST(CorridorGuard, ImpliedCurvatureIsZeroOnAStraightPath)
{
  EXPECT_NEAR(ImpliedCurvature(Straight(0.0).path), 0.0, 1.0e-6);
}

TEST(CorridorGuard, NearPerpendicularCorridorExceedsWhatTheCarCanDo)
{
  // 08-26 bag 의 60~90 deg 프레임은 100% 가 최대 곡률을 넘었다.
  const double kmax = CorridorGuardParameters{}.max_curvature;
  EXPECT_LT(ImpliedCurvature(Bent(20.0).path), kmax);
  EXPECT_GT(ImpliedCurvature(Bent(70.0).path), kmax);
}

TEST(CorridorGuard, InfeasibleCorridorIsReplacedByTheRememberedOne)
{
  CorridorGuard guard;
  CorridorGuardParameters parameters;      // A 켜짐, B 0.5 s

  auto good = Geometry(Straight(0.0));
  const auto first = guard.Apply(good, 0.30, 0.0, 1.0 / 15.0, parameters);
  EXPECT_FALSE(first.infeasible);
  EXPECT_FALSE(first.filled_from_memory);

  auto bad = Geometry(Bent(75.0));
  const auto second = guard.Apply(bad, 0.30, 0.0, 1.0 / 15.0, parameters);
  EXPECT_TRUE(second.infeasible);
  EXPECT_TRUE(second.filled_from_memory);
  // 직각 코리도가 아니라 기억된 직선이 나가야 한다.
  EXPECT_LT(ImpliedCurvature(bad.yellow.path), parameters.max_curvature);
}

TEST(CorridorGuard, DisablingTheCheckLetsTheInfeasibleCorridorThrough)
{
  CorridorGuard guard;
  CorridorGuardParameters off;
  off.max_curvature = 0.0;                 // A 끔
  auto good = Geometry(Straight(0.0));
  guard.Apply(good, 0.30, 0.0, 1.0 / 15.0, off);
  auto bad = Geometry(Bent(75.0));
  const auto report = guard.Apply(bad, 0.30, 0.0, 1.0 / 15.0, off);
  EXPECT_FALSE(report.infeasible);
  EXPECT_GT(ImpliedCurvature(bad.yellow.path), 2.0);   // 그대로 나갔다
}

TEST(CorridorGuard, MemoryExpires)
{
  CorridorGuard guard;
  CorridorGuardParameters parameters;
  parameters.memory_sec = 0.2;
  auto good = Geometry(Straight(0.0));
  guard.Apply(good, 0.30, 0.0, 1.0 / 15.0, parameters);
  PerceivedLaneGeometry empty;
  bool filled_late = true;
  for (int frame = 0; frame < 10; ++frame) {
    auto blank = empty;
    filled_late = guard.Apply(blank, 0.30, 0.0, 1.0 / 15.0, parameters).filled_from_memory;
  }
  EXPECT_FALSE(filled_late);   // 0.2 s 를 넘기면 더는 쓰지 않는다
}

TEST(CorridorGuard, CarryPointMovesThePastBackwards)
{
  // 시간 융합은 지평을 늘리지 못한다. 1 초 전에 0.95 m 앞에서 본 점은 0.49 m/s
  // 로 전진한 뒤 0.46 m 앞이 된다 — 더 멀어지지 않는다.
  const Point2D carried = CarryPoint(Point2D{0.95, 0.0}, 0.49, 0.0, 1.0);
  EXPECT_NEAR(carried.x, 0.46, 1.0e-6);
  EXPECT_LT(carried.x, 0.95);
}

TEST(CorridorGuard, RoadHalfWidthNeedsBothBoundaries)
{
  auto lanes = Geometry(Straight(0.0), 0.36);
  EXPECT_NEAR(RoadHalfWidth(lanes), 0.36, 1.0e-6);
  lanes.white_right = PlanningLane{};       // 한쪽만 보이면 모르는 것
  EXPECT_EQ(RoadHalfWidth(lanes), 0.0);
}

// ==================== 동적 속도 ====================

TEST(SpeedGovernor, SoftMinimumIsBelowBothAndNearTheSmaller)
{
  EXPECT_LT(SoftMinimum(1.0, 1.0, 0.1), 1.0);        // 둘이 같으면 조금 더 낮다
  EXPECT_NEAR(SoftMinimum(1.0, 5.0, 0.1), 1.0, 1.0e-6);   // 차이가 크면 min
  EXPECT_NEAR(SoftMinimum(1.0, 5.0, 0.0), 1.0, 1.0e-12);  // softness 0 이면 min
}

TEST(SpeedGovernor, EasyRoadRunsAboveCruise)
{
  // 랩타임은 쉬운 곳에서 번다. 네 상한이 모두 넉넉하면 순항이 아니라 상한까지.
  ControlParameters control;
  control.cruise_speed_mps = 0.30;
  control.maximum_speed_mps = 0.80;
  SpeedGovernorInput easy;
  easy.corridor_reach_m = 1.20;
  easy.road_half_width_m = 0.36;
  SpeedGovernorReport report;
  const double speed = GovernSpeed(easy, control, SpeedGovernorParameters{}, report);
  EXPECT_GT(speed, control.cruise_speed_mps);
}

TEST(SpeedGovernor, EachHazardSlowsItDown)
{
  ControlParameters control;
  control.cruise_speed_mps = 0.30;
  control.maximum_speed_mps = 0.80;
  control.minimum_speed_mps = 0.10;
  SpeedGovernorParameters parameters;
  SpeedGovernorInput easy;
  easy.corridor_reach_m = 1.20;
  easy.road_half_width_m = 0.36;
  SpeedGovernorReport report;
  const double baseline = GovernSpeed(easy, control, parameters, report);

  for (const char * what : {"curvature", "visibility", "width", "obstacle"}) {
    SpeedGovernorInput hard = easy;
    if (std::string(what) == "curvature") hard.corridor_curvature = 2.0;
    if (std::string(what) == "visibility") hard.corridor_reach_m = 0.40;
    if (std::string(what) == "width") hard.road_half_width_m = 0.24;
    if (std::string(what) == "obstacle") hard.obstacle_distance_m = 0.25;
    SpeedGovernorReport hard_report;
    EXPECT_LT(GovernSpeed(hard, control, parameters, hard_report), baseline) << what;
  }
}

TEST(SpeedGovernor, NeverGoesBelowTheFloorOrAboveTheCeiling)
{
  ControlParameters control;
  control.cruise_speed_mps = 0.30;
  control.maximum_speed_mps = 0.80;
  control.minimum_speed_mps = 0.15;
  SpeedGovernorInput awful;
  awful.corridor_curvature = 50.0;
  awful.corridor_reach_m = 0.05;
  awful.road_half_width_m = 0.05;
  awful.obstacle_distance_m = 0.01;
  SpeedGovernorReport report;
  const double speed = GovernSpeed(awful, control, SpeedGovernorParameters{}, report);
  EXPECT_GE(speed, control.minimum_speed_mps - 1.0e-9);
  EXPECT_LE(speed, control.maximum_speed_mps);
}
