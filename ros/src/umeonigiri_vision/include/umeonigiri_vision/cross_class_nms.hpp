// SPDX-License-Identifier: MIT
// Cross-class duplicate suppression to remove competing labels on the exact same physical object
// while keeping nested/contained small objects whose IoU against the enclosing box stays low.
#ifndef MEISTER_VISION__CROSS_CLASS_NMS_HPP_
#define MEISTER_VISION__CROSS_CLASS_NMS_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace umeonigiri_vision
{

template <typename BoxT>
inline float CrossClassBoxIoU(const BoxT & a, const BoxT & b) noexcept
{
  const float iw = std::min(a.x1, b.x1) - std::max(a.x0, b.x0);
  if (iw <= 0.0F) {
    return 0.0F;
  }
  const float ih = std::min(a.y1, b.y1) - std::max(a.y0, b.y0);
  if (ih <= 0.0F) {
    return 0.0F;
  }
  const float inter = iw * ih;
  const float area_a = std::max(0.0F, a.x1 - a.x0) * std::max(0.0F, a.y1 - a.y0);
  const float area_b = std::max(0.0F, b.x1 - b.x0) * std::max(0.0F, b.y1 - b.y0);
  const float uni = area_a + area_b - inter;
  return uni > 0.0F ? (inter / uni) : 0.0F;
}

template <typename BoxT>
inline bool IsValidCrossClassBox(const BoxT & b) noexcept
{
  return std::isfinite(b.x0) && std::isfinite(b.y0) &&
         std::isfinite(b.x1) && std::isfinite(b.y1) &&
         std::isfinite(b.score) && b.x1 > b.x0 && b.y1 > b.y0;
}

// Suppresses lower-scoring detections of a *different* class when IoU >= iou_thres.
// Preserves same-class boxes (handled by class-aware NMS) and nested boxes with lower IoU.
// Setting iou_thres <= 0 or >= 1 disables suppression (except dropping invalid/NaN boxes).
template <typename BoxT>
inline void SuppressCrossClassDuplicates(std::vector<BoxT> & boxes, float iou_thres = 0.72F)
{
  if (boxes.empty()) {
    return;
  }
  std::sort(
    boxes.begin(), boxes.end(),
    [](const BoxT & a, const BoxT & b) {
      const bool af = std::isfinite(a.score);
      const bool bf = std::isfinite(b.score);
      if (af != bf) {
        return af;
      }
      return a.score > b.score;
    });

  const float safe_iou = std::isfinite(iou_thres) ? iou_thres : 0.72F;
  const bool suppress_enabled = (safe_iou > 0.0F && safe_iou < 1.0F);

  std::vector<BoxT> kept;
  kept.reserve(boxes.size());
  for (const auto & cand : boxes) {
    if (!IsValidCrossClassBox(cand)) {
      continue;
    }
    bool suppressed = false;
    if (suppress_enabled) {
      for (const auto & ref : kept) {
        if (ref.class_id == cand.class_id) {
          continue;
        }
        if (CrossClassBoxIoU(ref, cand) >= safe_iou) {
          suppressed = true;
          break;
        }
      }
    }
    if (!suppressed) {
      kept.push_back(cand);
    }
  }
  boxes.swap(kept);
}

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION__CROSS_CLASS_NMS_HPP_
