// SPDX-License-Identifier: MIT
#include "umeonigiri_vision/nms.hpp"

#include <algorithm>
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
  std::vector<int> keep;
  const std::size_t n = boxes.size();
  if (n == 0) {
    return keep;
  }

  thread_local std::vector<int> order;
  thread_local std::vector<float> areas;
  thread_local std::vector<uint8_t> suppressed;

  order.clear();
  for (std::size_t i = 0; i < n; ++i) {
    if (scores[i] >= score_threshold && boxes[i].width > 0 && boxes[i].height > 0) {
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
    areas[i] = static_cast<float>(b.width) * static_cast<float>(b.height);
  }
  suppressed.assign(m, 0);
  keep.reserve(m);

  for (std::size_t i = 0; i < m; ++i) {
    if (suppressed[i]) {
      continue;
    }
    const int idx_i = order[i];
    keep.push_back(idx_i);
    const cv::Rect& bi = boxes[static_cast<std::size_t>(idx_i)];
    const int x1_i = bi.x;
    const int y1_i = bi.y;
    const int x2_i = bi.x + bi.width;
    const int y2_i = bi.y + bi.height;
    const float area_i = areas[i];

    for (std::size_t j = i + 1; j < m; ++j) {
      if (suppressed[j]) {
        continue;
      }
      const cv::Rect& bj = boxes[static_cast<std::size_t>(order[j])];
      const int iw = std::min(x2_i, bj.x + bj.width) - std::max(x1_i, bj.x);
      if (iw <= 0) {
        continue;
      }
      const int ih = std::min(y2_i, bj.y + bj.height) - std::max(y1_i, bj.y);
      if (ih <= 0) {
        continue;
      }
      const float inter = static_cast<float>(iw) * static_cast<float>(ih);
      const float uni = area_i + areas[j] - inter;
      if (uni > 0.0f && inter > iou_threshold * uni) {
        suppressed[j] = 1;
      }
    }
  }
  return keep;
}

}  // namespace umeonigiri_vision
