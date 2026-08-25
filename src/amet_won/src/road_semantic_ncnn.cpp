#include "amet_won/road_semantic_ncnn.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace amet_won
{

RoadSemanticNcnn::RoadSemanticNcnn(
  std::string model_directory,
  RoadSemanticConfig config)
: config_(std::move(config))
{
  if (config_.image_width <= 0 || config_.image_height <= 0 ||
    config_.output_y_start_px < 0 ||
    config_.output_y_start_px >= config_.image_height ||
    config_.input_width <= 0 || config_.input_height <= 0 || config_.ncnn_threads <= 0)
  {
    throw std::invalid_argument("semantic model geometry or thread count is invalid");
  }
  const auto directory = std::filesystem::path(std::move(model_directory));
  const auto parameter_path = directory / "model.ncnn.param";
  const auto weights_path = directory / "model.ncnn.bin";
  if (!std::filesystem::is_regular_file(parameter_path) ||
    !std::filesystem::is_regular_file(weights_path))
  {
    throw std::invalid_argument("model directory must contain model.ncnn.param and model.ncnn.bin");
  }

  network_.opt.num_threads = config_.ncnn_threads;
  network_.opt.use_vulkan_compute = false;
  network_.opt.use_fp16_packed = false;
  network_.opt.use_fp16_storage = false;
  network_.opt.use_fp16_arithmetic = false;
  if (network_.load_param(parameter_path.string().c_str()) != 0) {
    throw std::runtime_error("failed to load NCNN parameter file");
  }
  if (network_.load_model(weights_path.string().c_str()) != 0) {
    throw std::runtime_error("failed to load NCNN weights file");
  }
}

RoadSemanticResult RoadSemanticNcnn::infer(const cv::Mat & frame) const
{
  if (frame.empty() || frame.type() != CV_8UC3 ||
    frame.cols != config_.image_width || frame.rows != config_.image_height)
  {
    throw std::invalid_argument("semantic inference expects a 480x360 BGR frame");
  }

  const auto started = std::chrono::steady_clock::now();
  // 원본 전체를 비율을 유지한 채 Ultralytics 방식으로 letterbox한다.
  const double scale = std::min(
    static_cast<double>(config_.input_width) / config_.image_width,
    static_cast<double>(config_.input_height) / config_.image_height);
  const int resized_width = std::min(
    config_.input_width, static_cast<int>(std::lround(config_.image_width * scale)));
  const int resized_height = std::min(
    config_.input_height, static_cast<int>(std::lround(config_.image_height * scale)));
  const int padding_width = config_.input_width - resized_width;
  const int padding_height = config_.input_height - resized_height;
  const int padding_left = padding_width / 2;
  const int padding_right = padding_width - padding_left;
  const int padding_top = padding_height / 2;
  const int padding_bottom = padding_height - padding_top;

  cv::Mat resized;
  cv::resize(
    frame, resized, cv::Size(resized_width, resized_height),
    0.0, 0.0, cv::INTER_LINEAR);
  cv::Mat letterboxed;
  cv::copyMakeBorder(
    resized, letterboxed,
    padding_top, padding_bottom, padding_left, padding_right,
    cv::BORDER_CONSTANT, cv::Scalar(114, 114, 114));

  ncnn::Mat input = ncnn::Mat::from_pixels(
    letterboxed.data, ncnn::Mat::PIXEL_BGR2RGB,
    config_.input_width, config_.input_height);
  constexpr float normalization[] = {1.0F / 255.0F, 1.0F / 255.0F, 1.0F / 255.0F};
  input.substract_mean_normalize(nullptr, normalization);

  ncnn::Extractor extractor = network_.create_extractor();
  extractor.set_light_mode(true);
  if (extractor.input("in0", input) != 0) {
    throw std::runtime_error("failed to set NCNN input blob in0");
  }
  ncnn::Mat output;
  if (extractor.extract("out0", output) != 0 || output.empty()) {
    throw std::runtime_error("failed to extract NCNN output blob out0");
  }
  if (output.c != 1 || output.w != config_.input_width || output.h != config_.input_height) {
    throw std::runtime_error("unexpected NCNN semantic output shape");
  }

  // 먼저 letterbox padding을 float logit에서 제거하고, 원본 크기로 bilinear
  // 복원한 다음 0을 기준으로 이진화한다.
  const cv::Mat small_logits(
    output.h, output.w, CV_32FC1,
    const_cast<float *>(static_cast<const float *>(output.channel(0))));
  const cv::Mat unpadded_logits = small_logits(cv::Rect(
      padding_left, padding_top, resized_width, resized_height));
  cv::Mat full_logits;
  cv::resize(
    unpadded_logits, full_logits,
    cv::Size(config_.image_width, config_.image_height),
    0.0, 0.0, cv::INTER_LINEAR);

  RoadSemanticResult result;
  cv::compare(full_logits, config_.logit_threshold, result.road_mask, cv::CMP_GT);
  result.road_mask.rowRange(0, config_.output_y_start_px).setTo(0);
  result.inference_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - started).count();
  return result;
}

}  // namespace amet_won
