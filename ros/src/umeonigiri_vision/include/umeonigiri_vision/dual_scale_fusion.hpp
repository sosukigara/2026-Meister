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

struct TileDetections
{
  CropRegion crop;
  std::vector<FusionBox> boxes;
};

// Merge full-frame detections with one or more high-resolution tile detections (in tile-local coords).
// - Maps tile boxes to full-frame coordinates.
// - Prevents interior-tile-edge-clipped boxes from truncating overlapping unclipped boxes.
// - Computes exact multi-source confidence-weighted box fusion (WBF) across Full + Left + Right tiles.
// - Prevents boxes from the same tile from merging with each other while deduplicating overlapping tiles.
inline std::vector<FusionBox> FuseMultiScaleBoxes(
  const std::vector<FusionBox> & full_boxes,
  const std::vector<TileDetections> & tiles,
  int full_width = 0,
  int full_height = 0,
  float iou_thres = 0.45F)
{
  const float safe_iou = std::isfinite(iou_thres) ? std::clamp(iou_thres, 0.05F, 0.95F) : 0.45F;
  constexpr float kEdgeMarginPx = 3.0F;
  constexpr float kAgreementBoostFactor = 0.05F;
  constexpr float kMaxBoostedScore = 0.99F;

  struct AccBox
  {
    FusionBox box;
    float weight_sum = 0.0F;
    uint32_t source_mask = 0U;
    bool unclipped = true;
  };

  size_t reserve_n = full_boxes.size();
  for (const auto & t : tiles) {
    reserve_n += t.boxes.size();
  }
  std::vector<AccBox> acc;
  acc.reserve(reserve_n);
  for (const auto & b : full_boxes) {
    if (IsValidFusionBox(b)) {
      acc.push_back(AccBox{b, b.score, 1U, true});
    }
  }

  for (size_t ti = 0; ti < tiles.size(); ++ti) {
    const auto & tile = tiles[ti];
    const uint32_t tile_bit = (ti < 30) ? (1U << (ti + 1)) : 0U;
    const float ox = static_cast<float>(tile.crop.x);
    const float oy = static_cast<float>(tile.crop.y);
    const float cw = static_cast<float>(std::max(0, tile.crop.width));
    const float ch = static_cast<float>(std::max(0, tile.crop.height));

    const bool has_full_dims = (full_width > 0 && full_height > 0);
    const bool left_interior = !has_full_dims || (tile.crop.x > 0);
    const bool top_interior = !has_full_dims || (tile.crop.y > 0);
    const bool right_interior = !has_full_dims || (tile.crop.x + tile.crop.width < full_width);
    const bool bottom_interior = !has_full_dims || (tile.crop.y + tile.crop.height < full_height);

    for (const auto & cb : tile.boxes) {
      if (!IsValidFusionBox(cb)) {
        continue;
      }
      const bool touches_crop_edge =
        (cw > 2.0F * kEdgeMarginPx && ch > 2.0F * kEdgeMarginPx) &&
        ((left_interior && cb.x0 <= kEdgeMarginPx) ||
         (top_interior && cb.y0 <= kEdgeMarginPx) ||
         (right_interior && cb.x1 >= cw - kEdgeMarginPx) ||
         (bottom_interior && cb.y1 >= ch - kEdgeMarginPx));

      FusionBox mapped = cb;
      mapped.x0 += ox;
      mapped.x1 += ox;
      mapped.y0 += oy;
      mapped.y1 += oy;

      size_t best_idx = acc.size();
      float best_iou = 0.0F;
      for (size_t i = 0; i < acc.size(); ++i) {
        if (acc[i].box.class_id != mapped.class_id) {
          continue;
        }
        // Never merge two detections originating from the exact same tile.
        if (tile_bit != 0U && (acc[i].source_mask & tile_bit) != 0U) {
          continue;
        }
        const float iou = FusionBoxIoU(acc[i].box, mapped);
        const bool either_clipped = touches_crop_edge || !acc[i].unclipped;
        const float match_thres = either_clipped ? std::min(safe_iou, 0.25F) : safe_iou;
        if (iou >= match_thres && iou > best_iou) {
          best_iou = iou;
          best_idx = i;
        }
      }

      if (best_idx < acc.size()) {
        auto & ab = acc[best_idx];
        const float prev_score = ab.box.score;
        const float w2 = mapped.score;
        if (touches_crop_edge && ab.unclipped) {
          // Keep existing unclipped geometry; only apply multi-scale agreement boost.
        } else if (!touches_crop_edge && !ab.unclipped) {
          // Upgrade previously clipped tile box to the new unclipped geometry.
          ab.box.x0 = mapped.x0;
          ab.box.y0 = mapped.y0;
          ab.box.x1 = mapped.x1;
          ab.box.y1 = mapped.y1;
          ab.weight_sum = w2;
          ab.unclipped = true;
        } else {
          // Exact cumulative confidence-weighted box fusion (WBF).
          const float w1 = ab.weight_sum;
          const float wsum = w1 + w2;
          if (wsum > 0.0F) {
            ab.box.x0 = (w1 * ab.box.x0 + w2 * mapped.x0) / wsum;
            ab.box.y0 = (w1 * ab.box.y0 + w2 * mapped.y0) / wsum;
            ab.box.x1 = (w1 * ab.box.x1 + w2 * mapped.x1) / wsum;
            ab.box.y1 = (w1 * ab.box.y1 + w2 * mapped.y1) / wsum;
            ab.weight_sum = wsum;
          }
        }
        const float hi = std::max(prev_score, w2);
        const float lo = std::min(prev_score, w2);
        ab.box.score = std::min(kMaxBoostedScore, hi + kAgreementBoostFactor * lo);
        ab.source_mask |= tile_bit;
      } else {
        acc.push_back(AccBox{mapped, mapped.score, tile_bit, !touches_crop_edge});
      }
    }
  }

  std::vector<FusionBox> result;
  result.reserve(acc.size());
  for (const auto & ab : acc) {
    result.push_back(ab.box);
  }
  std::sort(
    result.begin(), result.end(),
    [](const FusionBox & a, const FusionBox & b) {return a.score > b.score;});
  return result;
}

// Merge full-frame detections with central high-resolution crop detections (in crop-local coords).
inline std::vector<FusionBox> FuseDualScaleBoxes(
  const std::vector<FusionBox> & full_boxes,
  const std::vector<FusionBox> & crop_local_boxes,
  const CropRegion & crop,
  float iou_thres = 0.45F)
{
  std::vector<TileDetections> tiles(1);
  tiles[0].crop = crop;
  tiles[0].boxes = crop_local_boxes;
  return FuseMultiScaleBoxes(full_boxes, tiles, 0, 0, iou_thres);
}

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION__DUAL_SCALE_FUSION_HPP_
