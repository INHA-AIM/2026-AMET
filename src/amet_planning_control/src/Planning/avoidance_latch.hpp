#ifndef AMET_PLANNING_CONTROL__PLANNING__AVOIDANCE_LATCH_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__AVOIDANCE_LATCH_HPP_

#include <cstdint>
#include <vector>

#include "Global/global.hpp"
#include "Planning/lane_pick.hpp"

enum class AvoidancePhase {kIdle, kCandidate, kAvoiding, kPassConfirm};

struct AvoidanceDecision
{
  TrackPathPickResult pick;
  AvoidancePhase phase{AvoidancePhase::kIdle};
  bool safe_to_drive{false};
  bool active{false};
  TrackPathRole held_role{TrackPathRole::kNone};
  std::size_t activation_confirm_count{0U};
  std::size_t pass_confirm_count{0U};
  bool pass_tracking_active{false};
};

// 후보 경로를 따라 차체 직사각형을 움직였을 때 모든 obstacle 안전 원과
// obstacle_clearance_margin_m 이상 떨어지는지 검사한다. 경로 앞에는 현재 차량 pose를
// 붙이고 2 cm 이하 간격으로 보간해 경로점 사이의 충돌도 놓치지 않는다.
[[nodiscard]] bool IsSweptVehiclePathClear(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);

// 라이다 장애물 하나를 2개 독립 scan에서 확인한 뒤 회피 경로를 latch한다.
// 활성 장애물이 차체 뒤를 안전하게 벗어나기 전에는 중앙/반대편으로 바꾸지 않는다.
class ObstacleAvoidanceLatch
{
public:
  [[nodiscard]] AvoidanceDecision Update(
    const PerceivedTrackGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
    const PlanningParameters & parameters, uint64 obstacle_sequence,
    float64 observation_time_sec, float64 speed_mps, float64 yaw_rate_rps,
    float64 wheelbase_m);

  [[nodiscard]] AvoidanceDecision Update(
    const PerceivedTrackGeometry & lanes, const std::vector<Obstacle2D> & obstacles,
    const PlanningParameters & parameters,
    const PathConditionerParameters & path_conditioner_parameters,
    uint64 obstacle_sequence, float64 observation_time_sec, float64 speed_mps,
    float64 yaw_rate_rps, float64 wheelbase_m);

  void Reset() noexcept;

private:
  AvoidancePhase phase_{AvoidancePhase::kIdle};
  uint64 last_obstacle_sequence_{0U};
  bool has_observation_sequence_{false};
  float64 last_observation_time_sec_{0.0};

  bool has_candidate_{false};
  Obstacle2D candidate_target_;
  std::size_t activation_confirm_count_{0U};

  TrackPathRole held_role_{TrackPathRole::kNone};
  float64 held_offset_m_{0.0};
  float64 active_obstacle_side_sign_{0.0};
  float64 remaining_pass_distance_m_{0.0};
  std::size_t pass_confirm_count_{0U};
};

[[nodiscard]] const char * AvoidancePhaseName(AvoidancePhase phase) noexcept;

#endif  // AMET_PLANNING_CONTROL__PLANNING__AVOIDANCE_LATCH_HPP_
