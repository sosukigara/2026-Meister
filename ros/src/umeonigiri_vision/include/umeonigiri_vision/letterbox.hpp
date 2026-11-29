// SPDX-License-Identifier: MIT
#ifndef MEISTER_VISION_LETTERBOX_HPP_
#define MEISTER_VISION_LETTERBOX_HPP_

#include <opencv2/core/mat.hpp>

namespace umeonigiri_vision {

// Default YOLOv8n input size (hand keypoint model uses 224).
inline constexpr int kYoloInputSize = 640;

inline constexpr int kYoloPadColor = 114;

struct LetterboxResult {
  cv::Mat padded;
  double ratio = 1.0;
  int pad_w = 0;
  int pad_h = 0;
};

// Zero-allocation letterbox reusing a preallocated canvas.
LetterboxResult LetterboxInto(const cv::Mat& image, cv::Mat& canvas,
                              int side = kYoloInputSize,
                              int color = kYoloPadColor);

// Skips cv::resize when scale == 1 to avoid interpolation rounding drift.
LetterboxResult Letterbox(const cv::Mat& image, int side = kYoloInputSize,
                          int color = kYoloPadColor);

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_LETTERBOX_HPP_
