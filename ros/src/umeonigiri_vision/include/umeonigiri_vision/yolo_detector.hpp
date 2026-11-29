// SPDX-License-Identifier: MIT
#ifndef MEISTER_VISION_YOLO_DETECTOR_HPP_
#define MEISTER_VISION_YOLO_DETECTOR_HPP_

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core/mat.hpp>

namespace umeonigiri_vision {

const std::vector<std::string>& CocoClasses();

struct Detection {
  int class_id = 0;
  std::string class_name;
  float confidence = 0.0f;
  float x1 = 0.0f;
  float y1 = 0.0f;
  float x2 = 0.0f;
  float y2 = 0.0f;
};

// Output tensor shape is (1, 84, N): [4 bbox + 80 classes]; N depends on input size (8400 for 640, 2100 for 320).
inline constexpr int kYoloBBoxCols = 4;
inline constexpr int kYoloNumClasses = 80;
inline constexpr int kYoloGridCells = 8400;

// Decodes (1, 84, grid_cells) ONNX output into source image coordinates.
std::vector<Detection> YoloPostprocess(
    const std::vector<float>& output, int grid_cells, double ratio, int pad_w,
    int pad_h, int image_width, int image_height, float conf_threshold,
    float iou_threshold);

class YoloDetector {
 public:
  YoloDetector(const std::string& model_path, float conf_threshold,
               float iou_threshold, int intra_op_threads);

  std::vector<Detection> Detect(const cv::Mat& image_bgr) const;

  const std::string& model_path() const { return model_path_; }

 private:
  std::string model_path_;
  float conf_threshold_;
  float iou_threshold_;
  int input_size_ = 640;
  int grid_cells_ = kYoloGridCells;
  std::shared_ptr<class OnnxSession> session_;
};

std::string ResolveYoloModelPath();

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_YOLO_DETECTOR_HPP_