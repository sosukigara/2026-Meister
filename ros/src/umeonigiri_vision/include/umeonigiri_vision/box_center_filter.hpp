// SPDX-License-Identifier: MIT
// Adaptive EMA center filter with O(1) flat cache for COCO classes to damp DFL quantization jitter.
#ifndef MEISTER_VISION_BOX_CENTER_FILTER_HPP_
#define MEISTER_VISION_BOX_CENTER_FILTER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>

namespace umeonigiri_vision {

struct SmoothedBox {
  double x0 = 0.0;
  double y0 = 0.0;
  double x1 = 0.0;
  double y1 = 0.0;
  double score = 0.0;
  int class_id = 0;
};

class BoxCenterFilter {
 public:
  explicit BoxCenterFilter(double alpha = 0.25, double max_jump_px = 12.0)
      : alpha_(std::isfinite(alpha) ? std::clamp(alpha, 0.05, 1.0) : 0.25),
        max_jump_px_sq_(
            (std::isfinite(max_jump_px) && max_jump_px > 0.0)
                ? max_jump_px * max_jump_px
                : 0.0) {}

  // Applies velocity-adaptive EMA if previous same-class center is within max_jump_px; otherwise resets.
  SmoothedBox Update(const SmoothedBox & measured) {
    SmoothedBox result = measured;
    if (!std::isfinite(measured.x0) || !std::isfinite(measured.y0) ||
        !std::isfinite(measured.x1) || !std::isfinite(measured.y1)) {
      return result;
    }
    const double cx = (measured.x0 + measured.x1) * 0.5;
    const double cy = (measured.y0 + measured.y1) * 0.5;
    if (!std::isfinite(cx) || !std::isfinite(cy)) {
      return result;
    }

    Entry* entry = FindOrInit(measured.class_id, cx, cy);
    if (entry == nullptr) {
      return result;
    }

    const double dx = cx - entry->x;
    const double dy = cy - entry->y;
    const double dist_sq = dx * dx + dy * dy;
    if (dist_sq > max_jump_px_sq_) {
      entry->x = cx;
      entry->y = cy;
      return result;
    }

    // Sub-pixel/small jitter uses tighter smoothing; larger motion ramps up to alpha_ to cut lag.
    const double gain = alpha_ * (0.5 + 0.5 * std::min(1.0, dist_sq / std::max(1.0, 0.25 * max_jump_px_sq_)));
    const double sx = entry->x + gain * dx;
    const double sy = entry->y + gain * dy;
    const double shift_x = sx - cx;
    const double shift_y = sy - cy;
    result.x0 += shift_x;
    result.x1 += shift_x;
    result.y0 += shift_y;
    result.y1 += shift_y;
    entry->x = sx;
    entry->y = sy;
    return result;
  }

  void Reset() {
    for (auto & e : fast_cache_) {
      e.valid = false;
    }
    overflow_.clear();
  }

 private:
  static constexpr int kFastCacheClasses = 80;

  struct Entry {
    double x = 0.0;
    double y = 0.0;
    bool valid = false;
  };

  Entry* FindOrInit(int class_id, double cx, double cy) {
    if (class_id >= 0 && class_id < kFastCacheClasses) {
      auto & slot = fast_cache_[static_cast<size_t>(class_id)];
      if (!slot.valid) {
        slot.x = cx;
        slot.y = cy;
        slot.valid = true;
        return nullptr;
      }
      return &slot;
    }
    auto [it, inserted] = overflow_.emplace(class_id, Entry{cx, cy, true});
    if (inserted) {
      return nullptr;
    }
    return &it->second;
  }

  double alpha_;
  double max_jump_px_sq_;
  std::array<Entry, kFastCacheClasses> fast_cache_{};
  std::unordered_map<int, Entry> overflow_;
};

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_BOX_CENTER_FILTER_HPP_
