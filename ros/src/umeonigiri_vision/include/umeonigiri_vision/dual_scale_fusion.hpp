// SPDX-License-Identifier: MIT
// Dual-scale Weighted Box Fusion (WBF) for merging full-frame and high-res central ROI detections.
#ifndef MEISTER_VISION__DUAL_SCALE_FUSION_HPP_
#define MEISTER_VISION__DUAL_SCALE_FUSION_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace umeonigiri_vision
{

struct FusionBox
{
  float x0 = 0.0F;
  float y0 = 0.0F;
  float x1 = 0.0F;
  float y1 = 0.0F;
  float score = 0.0F;
  int class_id = 0;
};

struct CropRegion
{
  int x = 0;
  int y = 0;
  int width = 0;
  int height = 0;
};

inline float FusionBoxIoU(const FusionBox & a, const FusionBox & b) noexcept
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

inline bool IsValidFusionBox(const FusionBox & b) noexcept
{
  return std::isfinite(b.x0) && std::isfinite(b.y0) &&
         std::isfinite(b.x1) && std::isfinite(b.y1) &&
         std::isfinite(b.score) && b.x1 > b.x0 && b.y1 > b.y0 && b.score > 0.0F;
}

// Merge full-frame detections with central high-resolution crop detections (in crop-local coords).
// - Maps crop boxes to full-frame coordinates.
// - Prevents crop-edge-clipped boxes from truncating overlapping full-frame boxes.
// - Confidence-weighted coordinate averaging + mild multi-scale agreement boost on same-class matches.
// - Preserves unique small objects detected only by the zoomed crop and outer objects from full-frame.
inline std::vector<FusionBox> FuseDualScaleBoxes(
  const std::vector<FusionBox> & full_boxes,
  const std::vector<FusionBox> & crop_local_boxes,
  const CropRegion & crop,
  float iou_thres = 0.45F)
{
  const float safe_iou = std::isfinite(iou_thres) ? std::clamp(iou_thres, 0.05F, 0.95F) : 0.45F;
  constexpr float kEdgeMarginPx = 3.0F;
  constexpr float kAgreementBoostFactor = 0.05F;
  constexpr float kMaxBoostedScore = 0.99F;

  std::vector<FusionBox> result;
  result.reserve(full_boxes.size() + crop_local_boxes.size());
  for (const auto & b : full_boxes) {
    if (IsValidFusionBox(b)) {
      result.push_back(b);
    }
  }
  const size_t full_count = result.size();
  std::vector<uint8_t> full_matched(full_count, 0);

  const float ox = static_cast<float>(crop.x);
  const float oy = static_cast<float>(crop.y);
  const float cw = static_cast<float>(std::max(0, crop.width));
  const float ch = static_cast<float>(std::max(0, crop.height));

  for (const auto & cb : crop_local_boxes) {
    if (!IsValidFusionBox(cb)) {
      continue;
    }
    const bool touches_crop_edge =
      (cw > 2.0F * kEdgeMarginPx && ch > 2.0F * kEdgeMarginPx) &&
      (cb.x0 <= kEdgeMarginPx || cb.y0 <= kEdgeMarginPx ||
       cb.x1 >= cw - kEdgeMarginPx || cb.y1 >= ch - kEdgeMarginPx);

    FusionBox mapped = cb;
    mapped.x0 += ox;
    mapped.x1 += ox;
    mapped.y0 += oy;
    mapped.y1 += oy;

    size_t best_idx = full_count;
    float best_iou = 0.0F;
    for (size_t i = 0; i < full_count; ++i) {
      if (result[i].class_id != mapped.class_id) {
        continue;
      }
      const float iou = FusionBoxIoU(result[i], mapped);
      // Use a slightly relaxed threshold when checking if a clipped crop box belongs to a full box.
      const float match_thres = touches_crop_edge ? std::min(safe_iou, 0.25F) : safe_iou;
      if (iou >= match_thres && iou > best_iou) {
        best_iou = iou;
        best_idx = i;
      }
    }

    if (best_idx < full_count) {
      auto & fb = result[best_idx];
      if (touches_crop_edge) {
        // Keep full-frame geometry (unclipped), only apply agreement confidence boost.
        const float hi = std::max(fb.score, mapped.score);
        const float lo = std::min(fb.score, mapped.score);
        fb.score = std::min(kMaxBoostedScore, hi + kAgreementBoostFactor * lo);
      } else {
        // Confidence-weighted box fusion (WBF) for tighter, lower-jitter coordinates.
        const float w1 = fb.score;
        const float w2 = mapped.score;
        const float wsum = w1 + w2;
        if (wsum > 0.0F) {
          fb.x0 = (w1 * fb.x0 + w2 * mapped.x0) / wsum;
          fb.y0 = (w1 * fb.y0 + w2 * mapped.y0) / wsum;
          fb.x1 = (w1 * fb.x1 + w2 * mapped.x1) / wsum;
          fb.y1 = (w1 * fb.y1 + w2 * mapped.y1) / wsum;
        }
        const float hi = std::max(w1, w2);
        const float lo = std::min(w1, w2);
        fb.score = std::min(kMaxBoostedScore, hi + kAgreementBoostFactor * lo);
      }
      full_matched[best_idx] = 1;
    } else {
      // Unique detection found by high-res central crop (typically small/distant objects).
      result.push_back(mapped);
    }
  }

  std::sort(
    result.begin(), result.end(),
    [](const FusionBox & a, const FusionBox & b) {return a.score > b.score;});
  return result;
}

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION__DUAL_SCALE_FUSION_HPP_
