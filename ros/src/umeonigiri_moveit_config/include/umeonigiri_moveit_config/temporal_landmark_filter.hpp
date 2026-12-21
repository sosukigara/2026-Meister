#ifndef UMEONIGIRI_MOVEIT_CONFIG__TEMPORAL_LANDMARK_FILTER_HPP_
#define UMEONIGIRI_MOVEIT_CONFIG__TEMPORAL_LANDMARK_FILTER_HPP_

// Lightweight temporal confirmation & velocity-adaptive sub-pixel EMA filter
// for overhead class-agnostic grasping.
// Suppresses single-frame false positives during driving while passing through
// low-latency smoothed centroids during overhead VISUAL_ALIGN IBVS.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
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
  double max_dt_reset_sec = 1.2;  // Must exceed 1/idle_detect_rate_hz (0.5 s at 2 Hz)
};

class TemporalLandmarkFilter
{
public:
  explicit TemporalLandmarkFilter(const TemporalFilterConfig & cfg = TemporalFilterConfig{})
  : cfg_(cfg)
  {
    cfg_.confirm_frames = std::max(1, cfg_.confirm_frames);
    cfg_.max_missed = std::max(0, cfg_.max_missed);
    cfg_.match_radius_px = std::isfinite(cfg_.match_radius_px) ?
      std::max(4.0, cfg_.match_radius_px) : 48.0;
    cfg_.ema_alpha = std::isfinite(cfg_.ema_alpha) ?
      std::clamp(cfg_.ema_alpha, 0.05, 1.0) : 0.45;
    cfg_.jitter_radius_px = std::isfinite(cfg_.jitter_radius_px) ?
      std::max(1.0, cfg_.jitter_radius_px) : 6.0;
    cfg_.max_dt_reset_sec = std::isfinite(cfg_.max_dt_reset_sec) ?
      std::max(0.1, cfg_.max_dt_reset_sec) : 1.2;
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
    bool require_confirmation,
    double dt_sec = -1.0)
  {
    if (std::isfinite(dt_sec) && dt_sec > cfg_.max_dt_reset_sec) {
      tracks_.clear();
    }
    const size_t n_det = detections.size();
    constexpr size_t kNoTrack = std::numeric_limits<size_t>::max();
    det_matched_.assign(n_det, 0);
    track_matched_.assign(tracks_.size(), 0);
    det_to_track_.assign(n_det, kNoTrack);

    // Global distance-sorted matching against velocity-predicted tracks prevents ID swaps on crossing.
    const double max_r2 = cfg_.match_radius_px * cfg_.match_radius_px;
    pairs_.clear();
    if (pairs_.capacity() < n_det * tracks_.size()) {
      pairs_.reserve(n_det * tracks_.size());
    }
    for (size_t di = 0; di < n_det; ++di) {
      const auto & d = detections[di];
      if (!std::isfinite(d.cx) || !std::isfinite(d.cy)) {
        continue;
      }
      for (size_t ti = 0; ti < tracks_.size(); ++ti) {
        const double pred_x = tracks_[ti].cx + (require_confirmation ? tracks_[ti].vx : 0.0);
        const double pred_y = tracks_[ti].cy + (require_confirmation ? tracks_[ti].vy : 0.0);
        const double dx = d.cx - pred_x;
        const double dy = d.cy - pred_y;
        const double d2 = dx * dx + dy * dy;
        if (d2 <= max_r2) {
          pairs_.push_back(PairCand{di, ti, d2});
        }
      }
    }
    std::sort(pairs_.begin(), pairs_.end(),
      [](const PairCand & a, const PairCand & b) {return a.d2 < b.d2;});

    for (const auto & p : pairs_) {
      if (det_matched_[p.di] || track_matched_[p.ti]) {
        continue;
      }
      det_matched_[p.di] = 1;
      track_matched_[p.ti] = 1;
      det_to_track_[p.di] = p.ti;
      const auto & d = detections[p.di];
      auto & tr = tracks_[p.ti];
      const double pred_x = tr.cx + (require_confirmation ? tr.vx : 0.0);
      const double pred_y = tr.cy + (require_confirmation ? tr.vy : 0.0);
      const double dx = d.cx - pred_x;
      const double dy = d.cy - pred_y;
      const double dist = std::hypot(dx, dy);
      // Tight smoothing for sub-pixel jitter; faster alpha-beta tracking on real motion.
      const double ramp = std::min(1.0, dist / cfg_.jitter_radius_px);
      const double gain = cfg_.ema_alpha * (0.35 + 0.65 * ramp);
      const double prev_cx = tr.cx;
      const double prev_cy = tr.cy;
      tr.cx = pred_x + gain * dx;
      tr.cy = pred_y + gain * dy;
      if (!require_confirmation) {
        tr.vx = 0.0;
        tr.vy = 0.0;
      } else if (dist > cfg_.jitter_radius_px) {
        constexpr double kBetaVel = 0.20;
        tr.vx = std::clamp(tr.vx + kBetaVel * (tr.cx - prev_cx - tr.vx), -30.0, 30.0);
        tr.vy = std::clamp(tr.vy + kBetaVel * (tr.cy - prev_cy - tr.vy), -30.0, 30.0);
      } else {
        tr.vx *= 0.5;
        tr.vy *= 0.5;
      }
      tr.hits = std::min(tr.hits + 1, 1000);
      tr.missed = 0;
    }

    // Age unmatched tracks and prune expired ones.
    for (size_t ti = 0; ti < tracks_.size(); ++ti) {
      if (!track_matched_[ti]) {
        ++tracks_[ti].missed;
      }
    }

    // Spawn tracks for unmatched detections (capped on non-expired tracks so expiring tracks do not starve new ones).
    constexpr size_t kMaxTracks = 64;
    size_t live_tracks = 0;
    for (const auto & t : tracks_) {
      if (t.missed <= cfg_.max_missed) {
        ++live_tracks;
      }
    }
    for (size_t di = 0; di < n_det; ++di) {
      if (det_matched_[di]) {
        continue;
      }
      if (live_tracks >= kMaxTracks) {
        break;
      }
      const auto & d = detections[di];
      if (!std::isfinite(d.cx) || !std::isfinite(d.cy)) {
        continue;
      }
      det_to_track_[di] = tracks_.size();
      tracks_.push_back(Track{d.cx, d.cy, 0.0, 0.0, 1, 0});
      ++live_tracks;
    }

    // Emit detections preserving caller priority order (e.g. closest-to-robot first).
    std::vector<VisualLandmark> out;
    out.reserve(n_det);
    for (size_t di = 0; di < n_det; ++di) {
      const size_t ti = det_to_track_[di];
      if (ti == kNoTrack || ti >= tracks_.size()) {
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
    double vx = 0.0;
    double vy = 0.0;
    int hits = 0;
    int missed = 0;
  };

  struct PairCand
  {
    size_t di;
    size_t ti;
    double d2;
  };

  TemporalFilterConfig cfg_;
  std::vector<Track> tracks_;
  std::vector<uint8_t> det_matched_;
  std::vector<uint8_t> track_matched_;
  std::vector<size_t> det_to_track_;
  std::vector<PairCand> pairs_;
};

}  // namespace umeonigiri_grasp

#endif  // UMEONIGIRI_MOVEIT_CONFIG__TEMPORAL_LANDMARK_FILTER_HPP_
