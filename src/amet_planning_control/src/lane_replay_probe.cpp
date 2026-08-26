// Replay recorded perception paths through the real planner and controller.
//
// Why a probe rather than a reimplementation
// ------------------------------------------
// The question "do three lines drive as steadily as five" is decided by
// SelectReferenceLane, PlanLocalPath and ComputeControlCommand, in that order.
// Rewriting any of them in a script to answer it would measure the rewrite.
// This links the same translation units the vehicle runs and feeds them paths
// from a text file, so what comes out is what the car would command.
//
// Input is one frame per line, all values in metres, tab-separated fields:
//
//   <field>=x0,y0;x1,y1;...    for path, left, right, center, line1, line2
//   speed=<m/s>                the wheel speed for that frame
//
// A field that is absent is an invalid lane.  Dropping center/line1/line2 from
// the file is therefore how the three-line case is asked for -- no code change,
// so the comparison cannot be contaminated by one.
//
// Output is one line per frame: which rung of the ladder was selected, the
// steering it produced, and the speed.  Steering sign flips per second across
// those lines is the wobble the car showed on track at 2.08-3.85 Hz.

#include <cmath>
#include <cstdlib>

#include "Control/speed_governor.hpp"
#include "Planning/corridor_guard.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "Control/control.hpp"
#include "Global/global.hpp"
#include "Planning/lane_pick.hpp"
#include "Planning/planning.hpp"

namespace
{

std::vector<Point2D> ParsePoints(const std::string & text)
{
  std::vector<Point2D> points;
  std::stringstream stream(text);
  std::string pair;
  while (std::getline(stream, pair, ';')) {
    if (pair.empty()) continue;
    const auto comma = pair.find(',');
    if (comma == std::string::npos) continue;
    points.push_back(Point2D{std::stod(pair.substr(0, comma)),
        std::stod(pair.substr(comma + 1))});
  }
  return points;
}

PlanningLane MakeLane(const std::vector<Point2D> & points)
{
  PlanningLane lane;
  if (points.size() < 2U) return lane;
  lane.valid = true;
  lane.path = points;
  lane.confidence = 1.0;
  lane.heading_rad = std::atan2(points[1].y - points[0].y, points[1].x - points[0].x);
  lane.has_corner = false;
  lane.distance_to_corner_m = 0.0;
  return lane;
}

const char * SourceName(LaneSource source)
{
  switch (source) {
    case LaneSource::kYellow: return "yellow";
    case LaneSource::kWhiteCenter: return "center";
    case LaneSource::kWhiteLine1: return "line1";
    case LaneSource::kWhiteLine2: return "line2";
    case LaneSource::kWhiteLeft: return "left";
    case LaneSource::kWhiteRight: return "right";
    default: return "none";
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cerr << "usage: lane_replay_probe <frames.txt>\n";
    return 2;
  }
  std::ifstream input(argv[1]);
  if (!input) {
    std::cerr << "cannot open " << argv[1] << "\n";
    return 2;
  }

  // config/control.yaml 의 값을 그대로 쓴다. 구조체 기본값은 보수적인
  // 다른 값이라, 그것으로 재생하면 차가 실제로 낼 명령이 아니다.
  PlanningParameters planning{};
  // 손잡이를 환경변수로 뺀다. 실차에서 무엇 때문에 달라졌는지 가르려면 bag
  // 위에서 하나씩 껐다 켤 수 있어야 한다.
  if (const char * v = std::getenv("LANE_CORNER_DEG")) planning.corner_inside_deg = std::stod(v);
  if (const char * v = std::getenv("LANE_HOLD_SCALE")) planning.lane_hold_scale = std::stod(v);
  if (const char * v = std::getenv("LANE_AVOID_MARGIN")) planning.avoid_margin_m = std::stod(v);
  ControlParameters control{};
  control.wheelbase_m = 0.18;
  control.control_point_offset_m = 0.0;
  control.cruise_speed_mps = 0.3;
  control.corner_speed_mps = 0.1;
  control.corner_slow_distance_m = 0.65;
  control.lookahead_min_m = 0.12;
  control.lookahead_max_m = 0.4;
  control.lookahead_speed_gain_sec = 0.0;
  control.corner_lookahead_m = 0.006;
  control.minimum_confidence = 0.0;
  control.stanley_gain_low_speed = 1.4;
  control.stanley_gain_high_speed = 0.1;
  control.gain_speed_min_mps = 0.0;
  control.gain_speed_max_mps = 1.0;
  control.stanley_softening_mps = 0.3;
  control.maximum_speed_mps = 2.0;
  control.maximum_steering_angle_rad = 0.349066;
  control.maximum_steering_rate_rps = 1.5;
  control.maximum_yaw_rate_rps = 0.4;
  control.maximum_lateral_acceleration_mps2 = 0.4;

  double previous_steering = std::nan("");
  double previous_speed = 0.0;
  LanePickMemory memory{};
  CorridorGuard guard{};
  CorridorGuardParameters guard_parameters{};
  SpeedGovernorParameters governor{};
  if (const char * v = std::getenv("CORRIDOR_MAX_K")) guard_parameters.max_curvature = std::stod(v);
  if (const char * v = std::getenv("CORRIDOR_MEMORY")) guard_parameters.memory_sec = std::stod(v);
  if (const char * v = std::getenv("SPEED_GOVERNOR")) governor.enable = std::stod(v) != 0.0;
  if (const char * v = std::getenv("SPEED_PREVIEW")) governor.preview_time_sec = std::stod(v);
  double yaw_rate = 0.0;
  const double dt = 1.0 / 15.0;

  std::string line;
  std::size_t frame = 0;
  while (std::getline(input, line)) {
    PerceivedLaneGeometry lanes;
    std::vector<Obstacle2D> obstacles;
    double speed = 0.30;
    std::stringstream fields(line);
    std::string field;
    while (std::getline(fields, field, '\t')) {
      const auto equals = field.find('=');
      if (equals == std::string::npos) continue;
      const std::string key = field.substr(0, equals);
      const std::string value = field.substr(equals + 1);
      if (key == "yaw") {
        yaw_rate = std::stod(value);
      } else if (key == "speed") {
        speed = std::stod(value);
        continue;
      }
      if (key == "obs") {
        std::stringstream items(value);
        std::string item;
        while (std::getline(items, item, ';')) {
          if (item.empty()) continue;
          std::stringstream parts(item);
          std::string a, b, c;
          std::getline(parts, a, ','); std::getline(parts, b, ',');
          std::getline(parts, c, ',');
          if (c.empty()) continue;
          obstacles.push_back(Obstacle2D{obstacles.size(), std::stod(a),
              std::stod(b), std::stod(c)});
        }
        continue;
      }
      const auto lane = MakeLane(ParsePoints(value));
      if (key == "path") lanes.yellow = lane;
      else if (key == "left") lanes.white_left = lane;
      else if (key == "right") lanes.white_right = lane;
      else if (key == "center") lanes.white_center = lane;
      else if (key == "line1") lanes.white_line1 = lane;
      else if (key == "line2") lanes.white_line2 = lane;
    }

    const auto report = guard.Apply(lanes, speed, yaw_rate, dt, guard_parameters);
    const auto pick = PickLane(lanes, obstacles, planning, &memory, dt, speed);
    if (!pick.valid) {
      std::cout << frame++ << "\tnone\tnan\t0\t0\tnone\t0\t0\t0\t0\t0\t0\n";
      previous_steering = std::nan("");
      continue;
    }
    const PlanningLane & driven = pick.lane;
    SpeedGovernorInput situation;
    situation.corridor_curvature = ImpliedCurvature(driven.path);
    if (!driven.path.empty()) situation.corridor_reach_m = driven.path.back().x;
    situation.road_half_width_m = RoadHalfWidth(lanes);
    if (pick.obstacles_on_road > 0U) {
      double nearest = 1.0e9;
      for (const auto & o : obstacles) if (o.x > 0.0) nearest = std::min(nearest, o.x);
      if (nearest < 1.0e8) situation.obstacle_distance_m = nearest;
    }
    const auto command = AdvancedStanleyControl(
      driven, speed, previous_speed, previous_steering, dt, control,
      &governor, &situation);
    previous_steering = command.steering_angle_rad;
    previous_speed = command.linear_velocity_mps;
    std::cout << frame++ << '\t' << SourceName(pick.source) << '\t'
              << command.steering_angle_rad << '\t'
              << command.linear_velocity_mps << '\t'
              << pick.obstacles_on_road << '\t'
              << SourceName(pick.desired) << '\t' << pick.corner_deg << '\t'
              << pick.target_step << '\t' << (pick.holding ? 1 : 0) << '\t'
              << (report.infeasible ? 1 : 0) << '\t'
              << (report.filled_from_memory ? 1 : 0) << '\t'
              << report.curvature << '\n';
  }
  return 0;
}
