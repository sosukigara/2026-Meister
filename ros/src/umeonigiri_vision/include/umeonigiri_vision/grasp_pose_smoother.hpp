// SPDX-License-Identifier: MIT
// 180-degree periodic grasp pose smoothing (single- and fixed-slot multi-object).
#ifndef MEISTER_VISION__GRASP_POSE_SMOOTHER_HPP_
#define MEISTER_VISION__GRASP_POSE_SMOOTHER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include <opencv2/core.hpp>

#include "umeonigiri_vision/rknn_yolo.hpp"

namespace umeonigiri_vision
{

struct GraspTarget
{
  cv::Point2f center;
  cv::Size2f size;
  float angle_deg = 0.0F;
  cv::RotatedRect rect;
};

inline float NormalizeGraspAngleDeg(float angle_deg) noexcept
{
  if (!std::isfinite(angle_deg)) {
    return 0.0F;
  }
  while (angle_deg <= -90.0F) {
    angle_deg += 180.0F;
  }
  while (angle_deg > 90.0F) {
    angle_deg -= 180.0F;
  }
  return angle_deg;
}

// Smooths 180-degree symmetric grasp orientation in doubled-angle (cos 2theta, sin 2theta) space
// to prevent +89 <-> -89 degree wrap flips, alongside position and size EMA smoothing.
class GraspPoseSmoother
{
public:
  explicit GraspPoseSmoother(float alpha = 0.35F, float reset_dist_px = 40.0F) noexcept
  : alpha_(std::isfinite(alpha) ? std::clamp(alpha, 0.05F, 1.0F) : 0.35F),
    reset_dist_sq_((std::isfinite(reset_dist_px) && reset_dist_px > 0.0F)
      ? reset_dist_px * reset_dist_px : 1600.0F)
  {}

  void Reset() noexcept
  {
    initialized_ = false;
    last_class_id_ = -999;
  }

  GraspTarget Update(const GraspTarget & meas, int class_id = -1) noexcept
  {
    if (!std::isfinite(meas.center.x) || !std::isfinite(meas.center.y) ||
        !std::isfinite(meas.size.width) || !std::isfinite(meas.size.height) ||
        !std::isfinite(meas.angle_deg)) {
      return meas;
    }
    constexpr float kDegToRad = 3.14159265358979323846F / 180.0F;
    constexpr float kRadToDeg = 180.0F / 3.14159265358979323846F;
    const float two_rad = 2.0F * NormalizeGraspAngleDeg(meas.angle_deg) * kDegToRad;
    const float c2 = std::cos(two_rad);
    const float s2 = std::sin(two_rad);

    const bool class_changed = (initialized_ && class_id != last_class_id_);
    const float prev_major = std::max(w_, h_);
    const float prev_minor = std::min(w_, h_);
    const float cur_major = std::max(meas.size.width, meas.size.height);
    const float cur_minor = std::min(meas.size.width, meas.size.height);
    const bool size_jumped = initialized_ && prev_major > 1e-3F && prev_minor > 1e-3F &&
      (cur_major / prev_major > 1.6F || cur_major / prev_major < 0.625F ||
       cur_minor / prev_minor > 1.6F || cur_minor / prev_minor < 0.625F);

    if (!initialized_ || class_changed || size_jumped) {
      initialized_ = true;
      last_class_id_ = class_id;
      cx_ = meas.center.x;
      cy_ = meas.center.y;
      w_ = meas.size.width;
      h_ = meas.size.height;
      cos2_ = c2;
      sin2_ = s2;
      return meas;
    }

    const float dx = meas.center.x - cx_;
    const float dy = meas.center.y - cy_;
    if (dx * dx + dy * dy > reset_dist_sq_) {
      cx_ = meas.center.x;
      cy_ = meas.center.y;
      w_ = meas.size.width;
      h_ = meas.size.height;
      cos2_ = c2;
      sin2_ = s2;
      return meas;
    }

    // Velocity-adaptive deadzone smoothing: damp small contour jitter (<1 px) while
    // keeping fast response on real arm/object motion.
    const float dist = std::hypot(dx, dy);
    const float t = std::clamp(dist / 6.0F, 0.0F, 1.0F);
    const float min_pos_alpha = std::min(0.12F, alpha_);
    const float pos_a = min_pos_alpha + t * (alpha_ - min_pos_alpha);
    const float pos_oma = 1.0F - pos_a;
    const float min_ang_alpha = std::min(0.15F, alpha_);
    const float ang_a = min_ang_alpha + t * (alpha_ - min_ang_alpha);
    const float ang_oma = 1.0F - ang_a;

    cx_ = pos_a * meas.center.x + pos_oma * cx_;
    cy_ = pos_a * meas.center.y + pos_oma * cy_;
    w_ = pos_a * meas.size.width + pos_oma * w_;
    h_ = pos_a * meas.size.height + pos_oma * h_;
    cos2_ = ang_a * c2 + ang_oma * cos2_;
    sin2_ = ang_a * s2 + ang_oma * sin2_;

    const float norm = std::hypot(cos2_, sin2_);
    float smooth_deg = meas.angle_deg;
    if (norm > 1e-4F) {
      cos2_ /= norm;
      sin2_ /= norm;
      smooth_deg = NormalizeGraspAngleDeg(0.5F * std::atan2(sin2_, cos2_) * kRadToDeg);
    }

    GraspTarget out = meas;
    out.center = cv::Point2f(cx_, cy_);
    out.size = cv::Size2f(w_, h_);
    out.angle_deg = smooth_deg;
    out.rect = cv::RotatedRect(out.center, out.size, smooth_deg);
    return out;
  }

private:
  float alpha_;
  float reset_dist_sq_;
  bool initialized_ = false;
  int last_class_id_ = -999;
  float cx_ = 0.0F;
  float cy_ = 0.0F;
  float w_ = 0.0F;
  float h_ = 0.0F;
  float cos2_ = 1.0F;
  float sin2_ = 0.0F;
};

// Fixed-slot multi-object grasp pose smoother (zero heap allocations) so every detected object
// gets independent 180-degree periodic orientation stabilization without cross-talk.
class MultiGraspPoseSmoother
{
public:
  explicit MultiGraspPoseSmoother(
    float alpha = 0.35F, float match_dist_px = 40.0F, int max_stale_frames = 5) noexcept
  : alpha_(alpha),
    match_dist_sq_(match_dist_px > 0.0F ? match_dist_px * match_dist_px : 1600.0F),
    max_stale_frames_(std::max(1, max_stale_frames))
  {}

  void Reset() noexcept
  {
    for (auto & slot : slots_) {
      slot.active = false;
      slot.stale = 0;
      slot.smoother.Reset();
    }
  }

  void SmoothAll(
    const std::vector<YoloBox> & boxes,
    std::vector<GraspTarget> & grasps,
    const std::vector<char> & valid) noexcept
  {
    std::array<bool, kMaxSlots> used{};
    for (auto & slot : slots_) {
      if (slot.active) {
        ++slot.stale;
      }
    }
    const size_t n = std::min({boxes.size(), grasps.size(), valid.size()});
    for (size_t i = 0; i < n; ++i) {
      if (!valid[i]) {
        continue;
      }
      const int cid = boxes[i].class_id;
      const cv::Point2f c = grasps[i].center;
      int best = -1;
      float best_d2 = match_dist_sq_;
      for (size_t s = 0; s < kMaxSlots; ++s) {
        if (!slots_[s].active || used[s] || slots_[s].class_id != cid) {
          continue;
        }
        const float dx = c.x - slots_[s].cx;
        const float dy = c.y - slots_[s].cy;
        const float d2 = dx * dx + dy * dy;
        if (d2 <= best_d2) {
          best_d2 = d2;
          best = static_cast<int>(s);
        }
      }
      if (best < 0) {
        int evict = 0;
        for (size_t s = 0; s < kMaxSlots; ++s) {
          if (!slots_[s].active) {
            best = static_cast<int>(s);
            break;
          }
          if (!used[s] && slots_[s].stale > slots_[evict].stale) {
            evict = static_cast<int>(s);
          }
        }
        if (best < 0) {
          best = evict;
        }
        slots_[best].active = true;
        slots_[best].class_id = cid;
        slots_[best].smoother = GraspPoseSmoother(alpha_, std::sqrt(match_dist_sq_));
      }
      used[best] = true;
      slots_[best].stale = 0;
      grasps[i] = slots_[best].smoother.Update(grasps[i], cid);
      slots_[best].cx = grasps[i].center.x;
      slots_[best].cy = grasps[i].center.y;
    }
    for (auto & slot : slots_) {
      if (slot.active && slot.stale > max_stale_frames_) {
        slot.active = false;
        slot.stale = 0;
        slot.smoother.Reset();
      }
    }
  }

private:
  static constexpr size_t kMaxSlots = 16;
  struct Slot
  {
    bool active = false;
    int class_id = -999;
    int stale = 0;
    float cx = 0.0F;
    float cy = 0.0F;
    GraspPoseSmoother smoother = GraspPoseSmoother(0.35F, 40.0F);
  };
  float alpha_;
  float match_dist_sq_;
  int max_stale_frames_;
  std::array<Slot, kMaxSlots> slots_{};
};

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION__GRASP_POSE_SMOOTHER_HPP_
