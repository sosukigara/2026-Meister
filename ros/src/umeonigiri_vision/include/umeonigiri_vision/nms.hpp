// SPDX-License-Identifier: MIT
// Delegates to cv::dnn::NMSBoxes for parity with Python/OpenCV NMS.
#ifndef MEISTER_VISION_NMS_HPP_
#define MEISTER_VISION_NMS_HPP_

#include <vector>

#include <opencv2/core/mat.hpp>

namespace umeonigiri_vision {

std::vector<int> NonMaximumSuppression(
    const std::vector<cv::Rect>& boxes, const std::vector<float>& scores,
    float score_threshold, float iou_threshold);

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_NMS_HPP_