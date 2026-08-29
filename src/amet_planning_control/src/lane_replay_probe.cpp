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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "Control/control.hpp"
#include "Control/speed_planner.hpp"
#include "Global/global.hpp"
#include "Planning/avoidance_latch.hpp"
#include "Planning/corner_inside_blender.hpp"
#include "Planning/directional_recovery.hpp"
#include "Planning/feasible_path_memory.hpp"
#include "Planning/lane_pick.hpp"
#include "Planning/path_conditioner.hpp"
#include "Planning/path_memory.hpp"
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

std::string EncodePoints(const std::vector<Point2D> & points)
{
  std::ostringstream output;
  for (std::size_t index = 0U; index < points.size(); ++index) {
    if (index > 0U) {output << ';';}
    output << points[index].x << ',' << points[index].y;
  }
  return output.str();
}

bool ParseGrid(const std::string & text, DrivableGrid & grid)
{
  const auto separator = text.find('|');
  if (separator == std::string::npos) {return false;}
  std::stringstream metadata(text.substr(0, separator));
  std::string value;
  std::vector<std::string> fields;
  while (std::getline(metadata, value, ',')) {fields.push_back(value);}
  if (fields.size() != 5U) {return false;}
  DrivableGrid parsed;
  parsed.resolution_m = std::stod(fields[0]);
  parsed.x_min_m = std::stod(fields[1]);
  parsed.y_min_m = std::stod(fields[2]);
  parsed.width = static_cast<std::size_t>(std::stoull(fields[3]));
  parsed.height = static_cast<std::size_t>(std::stoull(fields[4]));
  const std::size_t expected = parsed.width * parsed.height;
  parsed.data.reserve(expected);
  std::stringstream runs(text.substr(separator + 1U));
  std::string run;
  while (std::getline(runs, run, ',')) {
    const auto colon = run.find(':');
    if (colon == std::string::npos) {return false;}
    const int cell = std::stoi(run.substr(0, colon));
    const std::size_t count = static_cast<std::size_t>(std::stoull(run.substr(colon + 1U)));
    if (cell < -128 || cell > 127 || count > expected - parsed.data.size()) {return false;}
    parsed.data.insert(parsed.data.end(), count, static_cast<std::int8_t>(cell));
  }
  if (parsed.data.size() != expected) {return false;}
  grid = std::move(parsed);
  return true;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cerr << "usage: lane_replay_probe <frames.txt> [--raw] [--no-memory] "
                 "[--cruise-speed MPS] [--maximum-speed MPS] [--no-avoidance] "
                 "[--controller stanley|pp] [--no-speed-planner] "
                 "[--no-corner-inside] [--corner-inside-ratio R] "
                 "[--planned-lateral-acceleration MPS2] "
                 "[--recovery-creep-speed MPS]\n";
    return 2;
  }
  std::ifstream input(argv[1]);
  if (!input) {
    std::cerr << "cannot open " << argv[1] << "\n";
    return 2;
  }

  // config/system.yaml 의 실차 값을 그대로 쓴다. 구조체 기본값은 보수적인
  // 다른 값이라, 그것으로 재생하면 차가 실제로 낼 명령이 아니다.
  PlanningParameters planning{};
  PathConditionerParameters conditioner{};
  conditioner.maximum_curvature_m_inv = std::tan(18.0 * c_PI / 180.0) / 0.18;
  PathMemoryParameters memory_parameters{};
  TrackPathMemory path_memory;
  FeasiblePathMemory feasible_path_memory;
  FeasiblePathMemoryParameters feasible_path_parameters;
  ObstacleAvoidanceLatch avoidance_latch;
  CurvatureSpeedPlanner speed_planner;
  CurvatureSpeedPlannerParameters speed_planner_parameters;
  CornerInsideBlendParameters corner_inside_parameters;
  bool enable_avoidance = true;
  ControllerMode controller_mode = ControllerMode::kPurePursuit;
  double recovery_creep_speed_mps = 0.10;
  ControlParameters control{};
  control.wheelbase_m = 0.18;
  control.control_point_offset_m = 0.0;
  control.cruise_speed_mps = 0.5;
  control.corner_speed_mps = 0.1;
  control.corner_slow_distance_m = 0.65;
  control.lookahead_min_m = 0.12;
  control.lookahead_max_m = 0.4;
  control.lookahead_speed_gain_sec = 1.0;
  control.corner_lookahead_m = 0.06;
  control.minimum_confidence = 0.0;
  control.stanley_gain_low_speed = 1.4;
  control.stanley_gain_high_speed = 0.1;
  control.gain_speed_min_mps = 0.0;
  control.gain_speed_max_mps = 1.0;
  control.stanley_softening_mps = 0.3;
  control.maximum_speed_mps = 1.0;
  control.maximum_steering_angle_rad = 0.349066;
  control.maximum_steering_rate_rps = 10.471975512;
  control.maximum_yaw_rate_rps = 2.5;
  control.maximum_lateral_acceleration_mps2 = 2.5;
  for (int index = 2; index < argc; ++index) {
    const std::string option = argv[index];
    if (option == "--raw") {conditioner.enable = false;}
    if (option == "--no-memory") {memory_parameters.enable = false;}
    if (option == "--no-avoidance") {enable_avoidance = false;}
    if (option == "--no-speed-planner") {speed_planner_parameters.enable = false;}
    if (option == "--no-corner-inside") {corner_inside_parameters.enable = false;}
    if (option == "--controller" && index + 1 < argc) {
      const std::string controller = argv[++index];
      if (controller == "pp") {controller_mode = ControllerMode::kPurePursuit;}
      else if (controller == "stanley") {controller_mode = ControllerMode::kStanley;}
      else {
        std::cerr << "controller must be stanley or pp\n";
        return 2;
      }
    }
    if (option == "--cruise-speed" && index + 1 < argc) {
      control.cruise_speed_mps = std::stod(argv[++index]);
    }
    if (option == "--maximum-speed" && index + 1 < argc) {
      control.maximum_speed_mps = std::stod(argv[++index]);
    }
    if (option == "--planned-lateral-acceleration" && index + 1 < argc) {
      speed_planner_parameters.planned_lateral_acceleration_mps2 = std::stod(argv[++index]);
    }
    if (option == "--corner-inside-ratio" && index + 1 < argc) {
      corner_inside_parameters.maximum_inside_ratio = std::stod(argv[++index]);
    }
    if (option == "--recovery-creep-speed" && index + 1 < argc) {
      recovery_creep_speed_mps = std::stod(argv[++index]);
    }
  }
  if (!std::isfinite(recovery_creep_speed_mps) || recovery_creep_speed_mps < 0.0) {
    std::cerr << "recovery creep speed must be finite and non-negative\n";
    return 2;
  }
  ValidateCurvatureSpeedPlannerParameters(speed_planner_parameters);
  ValidateCornerInsideBlendParameters(corner_inside_parameters);

  double previous_steering = std::nan("");
  double previous_speed = 0.0;
  double previous_observation_time = std::nan("");

  std::string line;
  std::size_t frame = 0;
  while (std::getline(input, line)) {
    PerceivedTrackGeometry lanes;
    std::vector<Obstacle2D> obstacles;
    double speed = 0.30;
    double yaw_rate = 0.0;
    double observation_time = static_cast<double>(frame) / 15.0;
    uint64 sequence = frame + 1U;
    uint64 obstacle_sequence = frame + 1U;
    double obstacle_time = observation_time;
    OdomPose2D pose{true, 0.0, 0.0, 0.0};
    std::stringstream fields(line);
    std::string field;
    while (std::getline(fields, field, '\t')) {
      const auto equals = field.find('=');
      if (equals == std::string::npos) continue;
      const std::string key = field.substr(0, equals);
      const std::string value = field.substr(equals + 1);
      if (key == "speed") {
        speed = std::stod(value);
        continue;
      }
      if (key == "yaw") {
        yaw_rate = std::stod(value);
        continue;
      }
      if (key == "time") {
        observation_time = std::stod(value);
        continue;
      }
      if (key == "sequence") {
        sequence = static_cast<uint64>(std::stoull(value));
        continue;
      }
      if (key == "obs_sequence") {
        obstacle_sequence = static_cast<uint64>(std::stoull(value));
        continue;
      }
      if (key == "obs_time") {
        obstacle_time = std::stod(value);
        continue;
      }
      if (key == "grid") {
        if (!ParseGrid(value, lanes.drivable_grid)) {
          std::cerr << "invalid grid at frame " << frame << "\n";
          return 2;
        }
        continue;
      }
      if (key == "pose") {
        std::stringstream parts(value);
        std::string x, y, yaw;
        std::getline(parts, x, ','); std::getline(parts, y, ',');
        std::getline(parts, yaw, ',');
        if (!yaw.empty()) {
          pose = OdomPose2D{true, std::stod(x), std::stod(y), std::stod(yaw)};
        }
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
      // Probe input keeps legacy field keys so previously extracted bag text remains valid.
      if (key == "path" || key == "center") lanes.track_center = lane;
      else if (key == "left") lanes.left_track_boundary = lane;
      else if (key == "right") lanes.right_track_boundary = lane;
      else if (key == "line1") lanes.left_lane_center = lane;
      else if (key == "line2") lanes.right_lane_center = lane;
    }

    for (PlanningLane * lane : {&lanes.track_center, &lanes.left_track_boundary,
        &lanes.left_lane_center, &lanes.right_lane_center, &lanes.right_track_boundary})
    {
      lane->frame_sequence = sequence;
    }

    const bool new_segment = !std::isfinite(previous_observation_time) ||
      observation_time <= previous_observation_time ||
      observation_time - previous_observation_time > 0.25;
    const double dt = new_segment ? 1.0 / 15.0 :
      std::clamp(observation_time - previous_observation_time, 0.001, 0.10);
    if (new_segment) {
      path_memory.Reset();
      feasible_path_memory.Reset();
      avoidance_latch.Reset();
      speed_planner.Reset();
      previous_steering = std::nan("");
      previous_speed = std::clamp(speed, 0.0, control.maximum_speed_mps);
    }
    previous_observation_time = observation_time;

    PathMemoryReport memory_report;
    const auto memory_start = std::chrono::steady_clock::now();
    lanes = path_memory.Apply(
      lanes, pose, observation_time, memory_parameters, memory_report);
    const float64 memory_us = std::chrono::duration<float64, std::micro>(
      std::chrono::steady_clock::now() - memory_start).count();
    const PerceivedTrackGeometry sparse_recovery_lanes = lanes;
    TrackConditionReport condition_report;
    const auto condition_start = std::chrono::steady_clock::now();
    lanes = ConditionTrackPaths(lanes, planning, conditioner, condition_report);
    const float64 condition_us = std::chrono::duration<float64, std::micro>(
      std::chrono::steady_clock::now() - condition_start).count();
    AvoidanceDecision avoidance;
    TrackPathPickResult pick;
    const auto avoidance_start = std::chrono::steady_clock::now();
    if (enable_avoidance) {
      avoidance = avoidance_latch.Update(
        lanes, obstacles, planning, conditioner, obstacle_sequence, obstacle_time,
        speed, yaw_rate, control.wheelbase_m);
      pick = avoidance.pick;
    } else {
      pick = PickTrackPath(lanes, obstacles, planning, conditioner);
      avoidance.pick = pick;
      avoidance.safe_to_drive = pick.valid;
    }
    const float64 avoidance_us = std::chrono::duration<float64, std::micro>(
      std::chrono::steady_clock::now() - avoidance_start).count();
    bool recovered_feasible_path = false;
    CornerInsideBlendReport corner_inside_report;
    FeasiblePathRecoveryReport feasible_report;
    std::vector<Obstacle2D> collision_obstacles;
    if (!pick.valid) {
      if (enable_avoidance) {
        collision_obstacles = avoidance.active ?
          KeepNearbyLidarObstaclesForActiveAvoidance(obstacles) :
          KeepObstaclesOnRoad(obstacles, lanes);
      }
      const TrackPathRole required_role = avoidance.active ?
        avoidance.held_role : TrackPathRole::kNone;
      PlanningLane recovered;
      if (!avoidance.active || required_role != TrackPathRole::kNone) {
        recovered = feasible_path_memory.Recover(
          pose, observation_time, lanes.left_track_boundary, lanes.right_track_boundary,
          collision_obstacles, required_role, planning, conditioner,
          feasible_path_parameters, feasible_report);
      }
      if (feasible_report.valid) {
        pick.valid = true;
        pick.role = feasible_path_memory.role();
        pick.lane = std::move(recovered);
        recovered_feasible_path = true;
      }
    }
    if (!pick.valid) {
      // The selected replay intervals are after the start gate has opened. Match
      // the vehicle contract: a transient invalid path holds the last steering
      // and creeps rather than emitting an unrecoverable stop.  Do not reset the
      // controller history; a later valid frame resumes from the held command.
      const TrackPathRole recovery_path_role = avoidance.active ?
        avoidance.held_role : TrackPathRole::kTrackCenter;
      const float64 recovery_speed = std::min(
        recovery_creep_speed_mps, control.maximum_speed_mps);
      const auto directional_recovery = MakeSparseDirectionalRecovery(
        sparse_recovery_lanes, condition_report, recovery_path_role,
        collision_obstacles, previous_steering, dt, recovery_speed,
        planning, control);
      const bool used_directional_recovery = directional_recovery.valid();
      const float64 recovery_steering = used_directional_recovery ?
        directional_recovery.steering_angle_rad :
        (std::isfinite(previous_steering) ? previous_steering : 0.0);
      const std::string recovery_role = used_directional_recovery ?
        (avoidance.active ? "avoidance_five_line_blended_creep" :
        "lane_five_line_blended_creep") :
        (avoidance.active ? "avoidance_recovery_creep" : "lane_recovery_creep");
      std::cout << frame++ << '\t' << recovery_role << '\t'
                << recovery_steering << '\t' << recovery_speed << "\t0\t"
                << PathConditionStatusName(condition_report.track_center.status)
                << "\t0\t" << condition_us << '\t'
                << memory_report.filled_lane_count << '\t'
                << memory_report.extended_lane_count << '\t'
                << memory_report.appended_point_count << '\t' << memory_us << '\t'
                << observation_time << '\t'
                << (used_directional_recovery ?
                std::to_string(directional_recovery.target_point.x) : "nan") << '\t'
                << (used_directional_recovery ?
                std::to_string(directional_recovery.target_point.y) : "nan") << "\t\t"
                << AvoidancePhaseName(avoidance.phase) << '\t'
                << avoidance.active << '\t' << avoidance.safe_to_drive << '\t'
                << avoidance.activation_confirm_count << '\t'
                << avoidance.pass_confirm_count << '\t' << avoidance_us
                << "\t0\tnan\t0\t0\t0\t0\t0\t0\t"
                << memory_report.rejected_temporal_jump << '\t'
                << memory_report.temporal_jump_distance_m << '\t'
                << memory_report.temporal_jump_heading_rad << '\t'
                << memory_report.jump_confirmation_count << '\t'
                << used_directional_recovery << '\t'
                << avoidance.pass_tracking_active << '\t'
                << corner_inside_report.applied << '\t'
                << corner_inside_report.turn_sign << '\n';
      previous_steering = recovery_steering;
      previous_speed = recovery_speed;
      continue;
    }
    if (!recovered_feasible_path) {
      const auto corner_obstacles = enable_avoidance ?
        KeepObstaclesOnRoad(obstacles, lanes) : std::vector<Obstacle2D>{};
      pick.lane = BlendCornerInsidePath(
        lanes, pick.lane, pick.role, avoidance.active, corner_obstacles,
        planning, conditioner, corner_inside_parameters, corner_inside_report);
    }
    const PlanningLane & driven = pick.lane;
    if (!recovered_feasible_path) {
      feasible_path_memory.Remember(driven, pick.role, pose, observation_time);
    }
    const auto speed_plan_start = std::chrono::steady_clock::now();
    const auto speed_plan = speed_planner.Update(
      driven, speed, control, speed_planner_parameters);
    const float64 speed_plan_us = std::chrono::duration<float64, std::micro>(
      std::chrono::steady_clock::now() - speed_plan_start).count();
    if (!speed_plan.valid) {
      std::cerr << "invalid speed plan at frame " << frame << "\n";
      return 2;
    }
    const auto control_start = std::chrono::steady_clock::now();
    const auto command = TrackingControl(
      controller_mode, driven, speed, previous_speed, previous_steering, dt, control,
      speed_plan.enabled ? speed_plan.speed_limit_mps : -1.0);
    const float64 control_us = std::chrono::duration<float64, std::micro>(
      std::chrono::steady_clock::now() - control_start).count();
    previous_steering = command.steering_angle_rad;
    previous_speed = command.linear_velocity_mps;
    std::cout << frame++ << '\t' << TrackPathRoleName(pick.role) << '\t'
              << command.steering_angle_rad << '\t'
              << command.linear_velocity_mps << '\t'
              << pick.obstacles_on_road << '\t'
              << PathConditionStatusName(condition_report.track_center.status) << '\t'
              << condition_report.track_center.maximum_curvature_m_inv << '\t'
              << condition_us << '\t'
              << memory_report.filled_lane_count << '\t'
              << memory_report.extended_lane_count << '\t'
              << memory_report.appended_point_count << '\t' << memory_us << '\t'
              << observation_time << '\t' << command.target_point.x << '\t'
              << command.target_point.y << '\t' << EncodePoints(driven.path) << '\t'
              << AvoidancePhaseName(avoidance.phase) << '\t'
              << avoidance.active << '\t' << avoidance.safe_to_drive << '\t'
              << avoidance.activation_confirm_count << '\t'
              << avoidance.pass_confirm_count << '\t' << avoidance_us << '\t'
              << control_us << '\t' << speed_plan.speed_limit_mps << '\t'
              << speed_plan.robust_curvature_m_inv << '\t'
              << speed_plan.corner_distance_m << '\t' << speed_plan.corner_active << '\t'
              << speed_plan.limited_by_curvature << '\t' << speed_plan_us << '\t'
              << recovered_feasible_path << '\t'
              << memory_report.rejected_temporal_jump << '\t'
              << memory_report.temporal_jump_distance_m << '\t'
              << memory_report.temporal_jump_heading_rad << '\t'
              << memory_report.jump_confirmation_count << "\t0\t"
              << avoidance.pass_tracking_active << '\t'
              << corner_inside_report.applied << '\t'
              << corner_inside_report.turn_sign << '\n';
  }
  return 0;
}
