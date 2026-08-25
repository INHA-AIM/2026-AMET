#pragma once

#include <string>

#include <opencv2/core.hpp>

#include "amet_won/road_bev.hpp"

namespace amet_won
{

class RoadBevVisualizer
{
public:
  explicit RoadBevVisualizer(
    const RoadBevProcessor & processor,
    std::string window_name = "AMET model road BEV");
  ~RoadBevVisualizer();

  RoadBevVisualizer(const RoadBevVisualizer &) = delete;
  RoadBevVisualizer & operator=(const RoadBevVisualizer &) = delete;

  bool show(const cv::Mat & frame, const RoadBevResult & result) const;
  cv::Mat render(const cv::Mat & frame, const RoadBevResult & result) const;

private:
  const RoadBevProcessor & processor_;
  std::string window_name_;
};

}  // namespace amet_won
