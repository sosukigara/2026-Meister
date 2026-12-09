#ifndef UMEONIGIRI_MOVEIT_CONFIG__TEMPORAL_LANDMARK_FILTER_HPP_
#define UMEONIGIRI_MOVEIT_CONFIG__TEMPORAL_LANDMARK_FILTER_HPP_

// Lightweight temporal confirmation & velocity-adaptive sub-pixel EMA filter
// for overhead class-agnostic grasping.
// Suppresses single-frame false positives during driving while passing through
// low-latency smoothed centroids during overhead VISUAL_ALIGN IBVS.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "umeonigiri_moveit_config/visual_landmark_detector.hpp"

namespace umeonigiri_grasp
{

struct TemporalFilterConfig
{
  int confirm_frames = 2;       // Consecutive detections required during SEARCHING
  int max_missed = 2;           // Grace frames before dropping an active track
  double match_radius_px = 48.0;
  double ema_alpha = 0.45;      // Upper EMA gain on fast motion
  double jitter_radius_px = 6.0;
};

class TemporalLandmarkFilter
{
public:
  explicit TemporalLandmarkFilter(const TemporalFilterConfig & cfg = TemporalFilterConfig{})
  : cfg_(cfg)
  {
    cfg_.confirm_frames = std::max(1, cfg_.confirm_frames);
    cfg_.max_missed = std::max(0, cfg_.max_missed);
    cfg_.match_radius_px = std::max(4.0, cfg_.match_radius_px);
    cfg_.ema_alpha = std::clamp(cfg_.ema_alpha, 0.05, 1.0);
    cfg_.jitter_radius_px = std::max(1.0, cfg_.jitter_radius_px);
  }

  void reset()
  {
    tracks_.clear();
  }

  // Filter raw detections for the current frame.
  // When `require_confirmation` is true (e.g. driving SEARCHING), only tracks with
  // hits >= confirm_frames are emitted to avoid false-positive emergency stops.
  // When false (e.g. VISUAL_ALIGN IBVS), detections emit immediately with adaptive EMA smoothing.
  std::vector<VisualLandmark> update(
    const std::vector<VisualLandmark> & detections,
    bool require_confirmation)
  {
    const size_t n_det = detections.size();
    std::vector<uint8_t> det_matched(n_det, 0);
    std::vector<uint8_t> track_matched(tracks_.size(), 0);
    std::vector<size_t> det_to_track(n_det, tracks_.size());

    // Greedy nearest-neighbor matching (candidate count is typically <= 8).
    const double max_r2 = cfg_.match_radius_px * cfg_.match_radius_px;
    for (size_t di = 0; di < n_det; ++di) {
      const auto & d = detections[di];
      if (!std::isfinite(d.cx) || !std::isfinite(d.cy)) {
        continue;
      }
      size_t best_ti = tracks_.size();
      double best_d2 = max_r2;
      for (size_t ti = 0; ti < tracks_.size(); ++ti) {
        if (track_matched[ti]) {
          continue;
        }
        const double dx = d.cx - tracks_[ti].cx;
        const double dy = d.cy - tracks_[ti].cy;
        const double d2 = dx * dx + dy * dy;
        if (d2 <= best_d2) {
          best_d2 = d2;
          best_ti = ti;
        }
      }
      if (best_ti < tracks_.size()) {
        det_matched[di] = 1;
        track_matched[best_ti] = 1;
        det_to_track[di] = best_ti;
        auto & tr = tracks_[best_ti];
        const double dx = d.cx - tr.cx;
        const double dy = d.cy - tr.cy;
        const double dist = std::hypot(dx, dy);
        // Tight smoothing for sub-pixel jitter; faster tracking on real motion.
        const double ramp = std::min(1.0, dist / cfg_.jitter_radius_px);
        const double gain = cfg_.ema_alpha * (0.35 + 0.65 * ramp);
        tr.cx += gain * dx;
        tr.cy += gain * dy;
        tr.hits = std::min(tr.hits + 1, 1000);
        tr.missed = 0;
      }
    }

    // Age unmatched tracks and prune expired ones.
    for (size_t ti = 0; ti < tracks_.size(); ++ti) {
      if (!track_matched[ti]) {
        ++tracks_[ti].missed;
      }
    }

    // Spawn tracks for unmatched detections.
    for (size_t di = 0; di < n_det; ++di) {
      if (det_matched[di]) {
        continue;
      }
      const auto & d = detections[di];
      if (!std::isfinite(d.cx) || !std::isfinite(d.cy)) {
        continue;
      }
      det_to_track[di] = tracks_.size();
      tracks_.push_back(Track{d.cx, d.cy, 1, 0});
    }

    // Emit detections preserving caller priority order (e.g. closest-to-robot first).
    std::vector<VisualLandmark> out;
    out.reserve(n_det);
    for (size_t di = 0; di < n_det; ++di) {
      const size_t ti = det_to_track[di];
      if (ti >= tracks_.size()) {
        continue;
      }
      const auto & tr = tracks_[ti];
      if (require_confirmation && tr.hits < cfg_.confirm_frames) {
        continue;
      }
      VisualLandmark lm = detections[di];
      lm.cx = tr.cx;
      lm.cy = tr.cy;
      out.push_back(std::move(lm));
    }

    tracks_.erase(
      std::remove_if(
        tracks_.begin(), tracks_.end(),
        [this](const Track & t) {return t.missed > cfg_.max_missed;}),
      tracks_.end());

    return out;
  }

  size_t active_track_count() const noexcept {return tracks_.size();}

private:
  struct Track
  {
    double cx = 0.0;
    double cy = 0.0;
    int hits = 0;
    int missed = 0;
  };

  TemporalFilterConfig cfg_;
  std::vector<Track> tracks_;
};

}  // namespace umeonigiri_grasp

#endif  // UMEONIGIRI_MOVEIT_CONFIG__TEMPORAL_LANDMARK_FILTER_HPP_
