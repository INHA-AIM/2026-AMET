#pragma once

#include <string>

#include <net.h>
#include <opencv2/core.hpp>

namespace amet_won
{

struct RoadSemanticConfig
{
  int image_width{480};
  int image_height{360};
  // 추론은 원본 전체로 하고 출력 마스크의 y=0~120만 제거한다.
  int output_y_start_px{121};
  int input_width{320};
  int input_height{192};
  int ncnn_threads{1};
  float logit_threshold{0.0F};
};

struct RoadSemanticResult
{
  cv::Mat road_mask;
  double inference_ms{0.0};
};

class RoadSemanticNcnn
{
public:
  RoadSemanticNcnn(std::string model_directory, RoadSemanticConfig config = {});

  RoadSemanticResult infer(const cv::Mat & frame) const;
  const RoadSemanticConfig & config() const noexcept {return config_;}

private:
  RoadSemanticConfig config_;
  ncnn::Net network_;
};

}  // namespace amet_won
