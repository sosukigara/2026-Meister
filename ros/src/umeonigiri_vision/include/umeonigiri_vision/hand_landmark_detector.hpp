// SPDX-License-Identifier: MIT
#ifndef MEISTER_VISION_HAND_LANDMARK_DETECTOR_HPP_
#define MEISTER_VISION_HAND_LANDMARK_DETECTOR_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core/mat.hpp>

namespace umeonigiri_vision {

inline constexpr char kHandModelEnvVar[] = "MEISTER_VISION_HAND_MODEL";
inline constexpr char kHandModelFile[] = "hand_landmarks.onnx";
inline constexpr int kHandDefaultInputSize = 224;
inline constexpr int kHandDefaultNumLandmarks = 21;

// Hand keypoints in source pixel (x, y) coordinates, preserving model index order.
struct HandLandmarks {
  std::vector<cv::Point2f> landmarks;
  float confidence = 0.0f;
};

enum class TensorLayout { kNchw, kNhwc };

TensorLayout ProbeLayout(const std::vector<int64_t>& shape, int* input_size);

// Decodes (1, K, 3) output into source image coordinates; returns nullopt if below threshold.
std::optional<HandLandmarks> DecodeHandLandmarks(
    const std::vector<float>& output, int num_landmarks, int input_size,
    double ratio, int pad_w, int pad_h, int image_width, int image_height,
    float score_threshold);

class HandLandmarkDetector {
 public:
  HandLandmarkDetector(const std::string& model_path, float score_threshold,
                       int num_landmarks, int intra_op_threads);

  std::optional<HandLandmarks> Detect(const cv::Mat& image_bgr) const;

  const std::string& model_path() const { return model_path_; }

 private:
  std::string model_path_;
  float score_threshold_;
  int num_landmarks_;
  int input_size_ = kHandDefaultInputSize;
  TensorLayout layout_ = TensorLayout::kNchw;
  std::shared_ptr<class OnnxSession> session_;
};

std::string ResolveHandModelPath();

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_HAND_LANDMARK_DETECTOR_HPP_