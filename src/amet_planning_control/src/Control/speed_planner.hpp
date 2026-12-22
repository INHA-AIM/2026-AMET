#ifndef AMET_PLANNING_CONTROL__CONTROL__SPEED_PLANNER_HPP_
#define AMET_PLANNING_CONTROL__CONTROL__SPEED_PLANNER_HPP_

#include <cstddef>

#include "Global/global.hpp"

struct CurvatureSpeedPlannerParameters
{
  bool enable{true};
  // 차량 원점 anchor의 작은 기하 오차는 버리고, 모델이 안정적인 1.2 m까지만 쓴다.
  float64 preview_min_m{0.20};
  float64 preview_max_m{1.20};
  // 코너 상태는 절댓값 곡률로 좌/우를 동일하게 처리한다. exit를 낮게 둬
  // 코너 끝에서 직선/코너가 한 프레임마다 뒤집히지 않게 한다.
  float64 corner_enter_curvature_m_inv{0.55};
  float64 corner_exit_curvature_m_inv{0.35};
  std::size_t corner_enter_confirm_frames{2U};
  std::size_t corner_exit_confirm_frames{3U};
  // 주 속도계획의 승차감/접지 기준. 2.5 m/s^2 하드 가드는 ControlParameters에
  // 따로 남고, 실차 랩타임 튜닝은 이 값 하나를 주로 조절한다.
  float64 planned_lateral_acceleration_mps2{0.80};
  float64 approach_buffer_m{0.10};
};

struct CurvatureSpeedPlan
{
  bool valid{false};
  bool enabled{false};
  bool corner_active{false};
  bool limited_by_curvature{false};
  float64 robust_curvature_m_inv{0.0};
  float64 corner_distance_m{0.0};
  float64 curve_speed_mps{0.0};
  float64 speed_limit_mps{0.0};
};

void ValidateCurvatureSpeedPlannerParameters(
  const CurvatureSpeedPlannerParameters & parameters);

class CurvatureSpeedPlanner
{
public:
  [[nodiscard]] CurvatureSpeedPlan Update(
    const PlanningLane & lane, float64 actual_speed_mps,
    const ControlParameters & control_parameters,
    const CurvatureSpeedPlannerParameters & parameters);

  void Reset() noexcept;

private:
  bool corner_active_{false};
  std::size_t enter_confirm_count_{0U};
  std::size_t exit_confirm_count_{0U};
  uint64 last_frame_sequence_{0U};
  bool has_frame_sequence_{false};
};

#endif  // AMET_PLANNING_CONTROL__CONTROL__SPEED_PLANNER_HPP_
