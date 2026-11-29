// SPDX-License-Identifier: MIT
#ifndef MEISTER_VISION_DRAW_HPP_
#define MEISTER_VISION_DRAW_HPP_

#include <vector>

#include <opencv2/core/mat.hpp>

#include "umeonigiri_vision/yolo_detector.hpp"

namespace umeonigiri_vision {

inline constexpr double kLabelScale = 0.5;

cv::Mat DrawDetections(const cv::Mat& bgr,
                       const std::vector<Detection>& detections);

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_DRAW_HPP_