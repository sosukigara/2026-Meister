// SPDX-License-Identifier: MIT
// Visual-servo target selector using alpha-beta constant-velocity prediction to prevent target switching oscillation.
#ifndef MEISTER_VISION_TARGET_SELECTOR_HPP_
#define MEISTER_VISION_TARGET_SELECTOR_HPP_

#include <vector>

#include "umeonigiri_vision/yolo_detector.hpp"

namespace umeonigiri_vision {

struct Target {
  bool valid = false;
  Detection detection;
  // Normalized offset from image center in [-1, 1] (+right, +down).
  float offset_x = 0.0f;
  float offset_y = 0.0f;
  bool locked = false;
};

struct TargetSelectorOptions {
  int target_class = -1;  // -1 disables class filter
  float min_confidence = 0.25f;
  float lock_radius_px = 120.0f;
  // Grace frames before switching targets on brief detection dropout.
  int lock_grace_frames = 3;
  // Alpha-beta position gain (1.0 = raw measurement).
  float alpha_pos = 1.0f;
  // Alpha-beta velocity gain (0.0 = disable velocity prediction).
  float beta_vel = 0.0f;
};

class TargetSelector {
 public:
  explicit TargetSelector(TargetSelectorOptions options);

  Target Select(const std::vector<Detection>& detections, int image_width,
                int image_height);

  void Reset();

 private:
  bool IsCandidate(const Detection& det) const;

  TargetSelectorOptions options_;
  bool has_lock_ = false;
  int miss_count_ = 0;
  float last_center_x_ = 0.0f;
  float last_center_y_ = 0.0f;
  float vel_x_ = 0.0f;
  float vel_y_ = 0.0f;
  int last_class_ = -1;
};

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_TARGET_SELECTOR_HPP_
