// SPDX-License-Identifier: MIT
// Filters out full-frame, frame-spanning edge bars, border-hugging background regions,
// huge table/bed surfaces, corner-clipped fixtures, nested duplicate proposals, and
// uniform specular glare spots so only graspable foreground objects remain.
#ifndef MEISTER_VISION__BOX_BACKGROUND_FILTER_HPP_
#define MEISTER_VISION__BOX_BACKGROUND_FILTER_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include <opencv2/core.hpp>

namespace umeonigiri_vision
{

struct BackgroundBoxFilterConfig
{
  float max_area_ratio = 0.55F;           // Reject boxes covering more than this fraction of the frame
  float max_side_ratio = 0.82F;           // Reject boxes whose width or height spans most of the frame
  float border_margin_ratio = 0.025F;     // Margin considered "touching" an image edge
  float border_touch_max_area = 0.20F;    // Reject large boxes touching >= 3 frame borders
  float edge_touch_max_side_ratio = 0.65F;  // Reject edge-touching fixtures spanning >65% of one axis
  float corner_touch_max_area = 0.04F;    // Reject unknown FastSAM boxes wedged into a frame corner
  float bg_surface_max_area = 0.35F;      // Reject COCO bed(59)/dining table(60) above this area ratio
};

inline bool IsBackgroundOrFrameBox(
  float x0, float y0, float x1, float y1, int class_id,
  int frame_w, int frame_h, const BackgroundBoxFilterConfig & cfg) noexcept
{
  if (frame_w <= 0 || frame_h <= 0) {
    return false;
  }
  if (!std::isfinite(x0) || !std::isfinite(y0) ||
      !std::isfinite(x1) || !std::isfinite(y1)) {
    return true;
  }
  const float fw = static_cast<float>(frame_w);
  const float fh = static_cast<float>(frame_h);
  const float cx0 = std::clamp(x0, 0.0F, fw);
  const float cy0 = std::clamp(y0, 0.0F, fh);
  const float cx1 = std::clamp(x1, 0.0F, fw);
  const float cy1 = std::clamp(y1, 0.0F, fh);
  const float w = cx1 - cx0;
  const float h = cy1 - cy0;
  if (w <= 0.0F || h <= 0.0F) {
    return true;
  }

  const float w_ratio = w / fw;
  const float h_ratio = h / fh;
  const float area_ratio = w_ratio * h_ratio;

  if (cfg.max_area_ratio > 0.0F && area_ratio > cfg.max_area_ratio) {
    return true;
  }
  if (cfg.max_side_ratio > 0.0F && (w_ratio > cfg.max_side_ratio || h_ratio > cfg.max_side_ratio)) {
    return true;
  }

  const float mx = fw * std::max(0.0F, cfg.border_margin_ratio);
  const float my = fh * std::max(0.0F, cfg.border_margin_ratio);
  const bool touch_l = (cx0 <= mx);
  const bool touch_t = (cy0 <= my);
  const bool touch_r = (cx1 >= fw - mx);
  const bool touch_b = (cy1 >= fh - my);
  const int touched = (touch_l ? 1 : 0) + (touch_t ? 1 : 0) + (touch_r ? 1 : 0) + (touch_b ? 1 : 0);

  // Touching all 4 borders unconditionally means the box spans the camera frame itself.
  if (touched >= 4) {
    return true;
  }
  if (cfg.border_touch_max_area > 0.0F && area_ratio >= cfg.border_touch_max_area && touched >= 3) {
    return true;
  }
  // Edge-touching long strips (e.g. monitor bezel at bottom, wire rack on side).
  if (cfg.edge_touch_max_side_ratio > 0.0F && touched >= 1 &&
      (w_ratio > cfg.edge_touch_max_side_ratio || h_ratio > cfg.edge_touch_max_side_ratio)) {
    return true;
  }
  // Unknown (FastSAM) proposals wedged into a frame corner (e.g. clipped wall/floor gaps).
  const bool touches_corner = (touch_l || touch_r) && (touch_t || touch_b);
  if (cfg.corner_touch_max_area > 0.0F && class_id < 0 && touches_corner &&
      area_ratio >= cfg.corner_touch_max_area) {
    return true;
  }

  // COCO background surfaces: 59 = bed, 60 = dining table.
  if (cfg.bg_surface_max_area > 0.0F && (class_id == 59 || class_id == 60) &&
      area_ratio >= cfg.bg_surface_max_area) {
    return true;
  }
  return false;
}

// Removes lower-scoring overlapping or nested duplicate proposals (e.g. PCB inner chip + full PCB)
// within class-agnostic FastSAM detections.
template <typename BoxT>
inline void SuppressNestedDuplicates(
  std::vector<BoxT> & boxes, float iou_thres = 0.45F, float contain_thres = 0.80F)
{
  if (boxes.size() <= 1) {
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

  std::vector<BoxT> kept;
  kept.reserve(boxes.size());
  for (const auto & cand : boxes) {
    if (!std::isfinite(cand.x0) || !std::isfinite(cand.y0) ||
        !std::isfinite(cand.x1) || !std::isfinite(cand.y1) ||
        cand.x1 <= cand.x0 || cand.y1 <= cand.y0) {
      continue;
    }
    const float area_b = (cand.x1 - cand.x0) * (cand.y1 - cand.y0);
    bool dup = false;
    for (const auto & ref : kept) {
      const float iw = std::min(ref.x1, cand.x1) - std::max(ref.x0, cand.x0);
      if (iw <= 0.0F) {
        continue;
      }
      const float ih = std::min(ref.y1, cand.y1) - std::max(ref.y0, cand.y0);
      if (ih <= 0.0F) {
        continue;
      }
      const float inter = iw * ih;
      const float area_a = (ref.x1 - ref.x0) * (ref.y1 - ref.y0);
      const float uni = area_a + area_b - inter;
      const float iou = uni > 1e-6F ? (inter / uni) : 0.0F;
      const float min_area = std::min(area_a, area_b);
      const float contain = min_area > 1e-6F ? (inter / min_area) : 0.0F;
      if (iou > iou_thres || contain > contain_thres) {
        dup = true;
        break;
      }
    }
    if (!dup) {
      kept.push_back(cand);
    }
  }
  boxes.swap(kept);
}

// Rejects flat blown-out specular glare spots (very bright, near-achromatic, low internal texture)
// while keeping white real objects (e.g. remotes/boxes with dark LCDs, labels, or shadows).
inline bool IsSpecularHighlightBox(
  const cv::Mat & bgr, float x0, float y0, float x1, float y1,
  float min_luma = 225.0F, float max_chroma = 18.0F, float max_std = 20.0F) noexcept
{
  if (bgr.empty() || bgr.type() != CV_8UC3 ||
      !std::isfinite(x0) || !std::isfinite(y0) ||
      !std::isfinite(x1) || !std::isfinite(y1)) {
    return false;
  }
  const float bw = x1 - x0;
  const float bh = y1 - y0;
  if (bw < 6.0F || bh < 6.0F) {
    return false;
  }
  // Inspect central 60% interior to avoid desk edges bordering the glare spot.
  const int ix0 = std::clamp(static_cast<int>(std::floor(x0 + 0.2F * bw)), 0, bgr.cols - 1);
  const int iy0 = std::clamp(static_cast<int>(std::floor(y0 + 0.2F * bh)), 0, bgr.rows - 1);
  const int ix1 = std::clamp(static_cast<int>(std::ceil(x1 - 0.2F * bw)), ix0 + 1, bgr.cols);
  const int iy1 = std::clamp(static_cast<int>(std::ceil(y1 - 0.2F * bh)), iy0 + 1, bgr.rows);
  const int step_x = std::max(1, (ix1 - ix0) / 16);
  const int step_y = std::max(1, (iy1 - iy0) / 16);

  double luma_sum = 0.0;
  double luma_sq = 0.0;
  double chroma_sum = 0.0;
  int count = 0;
  for (int y = iy0; y < iy1; y += step_y) {
    const uint8_t * row = bgr.ptr<uint8_t>(y);
    for (int x = ix0; x < ix1; x += step_x) {
      const int b = row[x * 3];
      const int g = row[x * 3 + 1];
      const int r = row[x * 3 + 2];
      const float luma = 0.114F * b + 0.587F * g + 0.299F * r;
      const int chroma = std::max({r, g, b}) - std::min({r, g, b});
      luma_sum += luma;
      luma_sq += luma * luma;
      chroma_sum += chroma;
      ++count;
    }
  }
  if (count == 0) {
    return false;
  }
  const double mean_luma = luma_sum / count;
  const double mean_chroma = chroma_sum / count;
  const double var = std::max(0.0, (luma_sq / count) - mean_luma * mean_luma);
  const double std_luma = std::sqrt(var);
  return (mean_luma >= min_luma && mean_chroma <= max_chroma && std_luma <= max_std);
}

template <typename BoxT>
inline void FilterBackgroundBoxes(
  std::vector<BoxT> & boxes, int frame_w, int frame_h,
  const BackgroundBoxFilterConfig & cfg = BackgroundBoxFilterConfig{})
{
  if (boxes.empty() || frame_w <= 0 || frame_h <= 0) {
    return;
  }
  boxes.erase(
    std::remove_if(
      boxes.begin(), boxes.end(),
      [frame_w, frame_h, &cfg](const BoxT & b) {
        return IsBackgroundOrFrameBox(
          b.x0, b.y0, b.x1, b.y1, b.class_id, frame_w, frame_h, cfg);
      }),
    boxes.end());
}

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION__BOX_BACKGROUND_FILTER_HPP_
