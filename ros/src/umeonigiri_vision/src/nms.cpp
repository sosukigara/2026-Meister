// SPDX-License-Identifier: MIT
#include "umeonigiri_vision/nms.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace umeonigiri_vision {

std::vector<int> NonMaximumSuppression(const std::vector<cv::Rect>& boxes,
                                       const std::vector<float>& scores,
                                       float score_threshold,
                                       float iou_threshold) {
  if (boxes.size() != scores.size()) {
    throw std::invalid_argument("NMS: boxes と scores の長さが違います");
  }
  if (!std::isfinite(score_threshold) || !std::isfinite(iou_threshold)) {
    throw std::invalid_argument("NMS: しきい値は有限値である必要があります");
  }
  std::vector<int> keep;
  const std::size_t n = boxes.size();
  if (n == 0) {
    return keep;
  }

  thread_local std::vector<int> order;
  thread_local std::vector<double> areas;
  thread_local std::vector<uint8_t> suppressed;

  order.clear();
  for (std::size_t i = 0; i < n; ++i) {
    if (std::isfinite(scores[i]) && scores[i] >= score_threshold &&
        boxes[i].width > 0 && boxes[i].height > 0) {
      order.push_back(static_cast<int>(i));
    }
  }
  if (order.empty()) {
    return keep;
  }

  std::sort(order.begin(), order.end(), [&scores](int a, int b) {
    return scores[static_cast<std::size_t>(a)] > scores[static_cast<std::size_t>(b)];
  });

  const std::size_t m = order.size();
  areas.resize(m);
  for (std::size_t i = 0; i < m; ++i) {
    const cv::Rect& b = boxes[static_cast<std::size_t>(order[i])];
    areas[i] = static_cast<double>(b.width) * static_cast<double>(b.height);
  }
  suppressed.assign(m, 0);
  keep.reserve(m);

  const double iou_thresh = static_cast<double>(iou_threshold);
  for (std::size_t i = 0; i < m; ++i) {
    if (suppressed[i]) {
      continue;
    }
    const int idx_i = order[i];
    keep.push_back(idx_i);
    const cv::Rect& bi = boxes[static_cast<std::size_t>(idx_i)];
    const int64_t x1_i = static_cast<int64_t>(bi.x);
    const int64_t y1_i = static_cast<int64_t>(bi.y);
    const int64_t x2_i = x1_i + static_cast<int64_t>(bi.width);
    const int64_t y2_i = y1_i + static_cast<int64_t>(bi.height);
    const double area_i = areas[i];

    for (std::size_t j = i + 1; j < m; ++j) {
      if (suppressed[j]) {
        continue;
      }
      const cv::Rect& bj = boxes[static_cast<std::size_t>(order[j])];
      const int64_t x1_j = static_cast<int64_t>(bj.x);
      const int64_t x2_j = x1_j + static_cast<int64_t>(bj.width);
      const int64_t iw = std::min(x2_i, x2_j) - std::max(x1_i, x1_j);
      if (iw <= 0) {
        continue;
      }
      const int64_t y1_j = static_cast<int64_t>(bj.y);
      const int64_t y2_j = y1_j + static_cast<int64_t>(bj.height);
      const int64_t ih = std::min(y2_i, y2_j) - std::max(y1_i, y1_j);
      if (ih <= 0) {
        continue;
      }
      const double inter = static_cast<double>(iw) * static_cast<double>(ih);
      const double uni = area_i + areas[j] - inter;
      if (uni > 0.0 && inter > iou_thresh * uni) {
        suppressed[j] = 1;
      }
    }
  }
  return keep;
}

}  // namespace umeonigiri_vision
