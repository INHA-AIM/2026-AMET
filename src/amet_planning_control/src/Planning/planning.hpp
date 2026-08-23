#ifndef AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_
#define AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_

#include "Global/global.hpp"

void ValidatePlanningParameters(const PlanningParameters & parameters);
[[nodiscard]] std::vector<Point2D> SampleReferencePath(
  const std::vector<Point2D> & reference_path, const PlanningParameters & parameters);
[[nodiscard]] std::vector<Point2D> CalculateCandidatePath(
  const std::vector<Point2D> & sampled_reference, float64 lateral_offset_m);
[[nodiscard]] bool IsPathCollision(
  const std::vector<Point2D> & path, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);
[[nodiscard]] float64 CalculatePathCost(
  const std::vector<Point2D> & path, float64 lateral_offset_m,
  const PlanningParameters & parameters);
[[nodiscard]] PlanningResult PlanLocalPath(
  const PlanningLane & reference_lane, const std::vector<Obstacle2D> & obstacles,
  const PlanningParameters & parameters);

#endif  // AMET_PLANNING_CONTROL__PLANNING__PLANNING_HPP_
