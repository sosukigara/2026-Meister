#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace umeonigiri_vision
{

struct TrackerConfig
{
  float iou_threshold = 0.30F;      // Min IoU for same-class association
  int min_hits = 2;                 // Consecutive hits before emitting a high-score track
  int max_missed = 4;               // Max missed frames before dropping a track (covers alternating zoom phases)
  float alpha = 0.65F;              // Alpha-beta position/size gain
  float beta = 0.25F;               // Alpha-beta velocity gain
  float high_score_thres = 0.40F;   // Stage-1 high-confidence threshold (ByteTrack)
  float low_spawn_thres = 0.22F;    // Minimum score for temporal-consensus tentative track spawn
  int low_score_min_hits = 4;       // Consecutive hits required to promote a low-score tentative track
  float missed_vel_damping = 0.80F; // Velocity decay per missed frame to prevent occlusion runaway
};

struct TrackInputBox
{
  float x0 = 0.0F;
  float y0 = 0.0F;
  float x1 = 0.0F;
  float y1 = 0.0F;
  float score = 0.0F;
  int class_id = 0;
};

struct TrackedBox
{
  uint64_t track_id = 0;
  float x0 = 0.0F;
  float y0 = 0.0F;
  float x1 = 0.0F;
  float y1 = 0.0F;
  float score = 0.0F;
  int class_id = 0;
  int hits = 0;
  int missed = 0;
};

// ByteTrack-style multi-object tracker with global best-pair IoU matching and damped velocity prediction.
class MultiObjectTracker
{
public:
  explicit MultiObjectTracker(const TrackerConfig & cfg = TrackerConfig{})
  : cfg_(SanitizeConfig(cfg)) {}

  void Reset()
  {
    tracks_.clear();
    next_id_ = 1;
  }

  void SetHighScoreThreshold(float thres) noexcept
  {
    if (std::isfinite(thres)) {
      cfg_.high_score_thres = std::clamp(thres, 0.0F, 1.0F);
    }
  }

  std::vector<TrackedBox> Update(const std::vector<TrackInputBox> & detections)
  {
    for (auto & tr : tracks_) {
      if (tr.missed > 0) {
        tr.vx *= cfg_.missed_vel_damping;
        tr.vy *= cfg_.missed_vel_damping;
      }
      tr.x0 += tr.vx;
      tr.x1 += tr.vx;
      tr.y0 += tr.vy;
      tr.y1 += tr.vy;
      tr.missed += 1;
      tr.matched_this_frame = false;
    }

    det_used_.assign(detections.size(), 0);
    for (size_t i = 0; i < detections.size(); ++i) {
      const auto & d = detections[i];
      if (!std::isfinite(d.x0) || !std::isfinite(d.y0) ||
          !std::isfinite(d.x1) || !std::isfinite(d.y1) ||
          !std::isfinite(d.score) || d.x1 <= d.x0 || d.y1 <= d.y0) {
        det_used_[i] = 1;
      }
    }

    MatchStage(detections, /*high_only=*/ true);
    MatchStage(detections, /*high_only=*/ false);

    for (size_t i = 0; i < detections.size(); ++i) {
      if (det_used_[i]) {
        continue;
      }
      const auto & d = detections[i];
      const bool is_low = (d.score < cfg_.high_score_thres);
      if (is_low) {
        // Temporal consensus promotion: allow persistent low-score small/distant objects (>= low_spawn_thres)
        // to spawn a strict tentative track that only emits after low_score_min_hits consecutive frames.
        // Always enforce regardless of min_hits so min_hits=1 never leaks single-frame low-score noise.
        if (d.score < cfg_.low_spawn_thres || cfg_.low_score_min_hits <= 0) {
          continue;
        }
      }
      TrackState tr{};
      tr.id = next_id_++;
      tr.x0 = d.x0;
      tr.y0 = d.y0;
      tr.x1 = d.x1;
      tr.y1 = d.y1;
      tr.score = d.score;
      tr.class_id = d.class_id;
      tr.hits = 1;
      tr.missed = 0;
      tr.matched_this_frame = true;
      tr.spawned_low = is_low;
      tracks_.push_back(tr);
    }

    tracks_.erase(
      std::remove_if(
        tracks_.begin(), tracks_.end(),
        [this](const TrackState & tr) {
          // Drop unconfirmed low-score tentative tracks immediately on any missed frame to block noise.
          if (tr.spawned_low && tr.hits < cfg_.low_score_min_hits && tr.missed > 0) {
            return true;
          }
          return tr.missed > cfg_.max_missed;
        }),
      tracks_.end());

    std::vector<TrackedBox> out;
    out.reserve(tracks_.size());
    for (const auto & tr : tracks_) {
      const int req_hits = tr.spawned_low ? cfg_.low_score_min_hits : cfg_.min_hits;
      if (tr.hits >= req_hits) {
        TrackedBox b{};
        b.track_id = tr.id;
        b.x0 = tr.x0;
        b.y0 = tr.y0;
        b.x1 = tr.x1;
        b.y1 = tr.y1;
        b.score = tr.score;
        b.class_id = tr.class_id;
        b.hits = tr.hits;
        b.missed = tr.missed;
        out.push_back(b);
      }
    }

    std::sort(
      out.begin(), out.end(),
      [](const TrackedBox & a, const TrackedBox & b) {return a.score > b.score;});
    return out;
  }

  static float ComputeIoU(
    float ax0, float ay0, float ax1, float ay1,
    float bx0, float by0, float bx1, float by1) noexcept
  {
    const float iw = std::min(ax1, bx1) - std::max(ax0, bx0);
    if (iw <= 0.0F) {
      return 0.0F;
    }
    const float ih = std::min(ay1, by1) - std::max(ay0, by0);
    if (ih <= 0.0F) {
      return 0.0F;
    }
    const float inter = iw * ih;
    const float area_a = std::max(0.0F, ax1 - ax0) * std::max(0.0F, ay1 - ay0);
    const float area_b = std::max(0.0F, bx1 - bx0) * std::max(0.0F, by1 - by0);
    const float uni = area_a + area_b - inter;
    return uni > 0.0F ? (inter / uni) : 0.0F;
  }

private:
  struct TrackState
  {
    uint64_t id = 0;
    float x0 = 0.0F;
    float y0 = 0.0F;
    float x1 = 0.0F;
    float y1 = 0.0F;
    float vx = 0.0F;
    float vy = 0.0F;
    float score = 0.0F;
    int class_id = 0;
    int hits = 0;
    int missed = 0;
    bool matched_this_frame = false;
    bool spawned_low = false;
  };

  struct MatchPair
  {
    size_t det_idx = 0;
    size_t track_idx = 0;
    float iou = 0.0F;
  };

  void MatchStage(
    const std::vector<TrackInputBox> & detections,
    bool high_only)
  {
    pairs_.clear();
    for (size_t di = 0; di < detections.size(); ++di) {
      if (det_used_[di]) {
        continue;
      }
      const auto & d = detections[di];
      if (high_only && d.score < cfg_.high_score_thres) {
        continue;
      }
      if (!high_only && d.score >= cfg_.high_score_thres) {
        continue;
      }

      for (size_t ti = 0; ti < tracks_.size(); ++ti) {
        const auto & tr = tracks_[ti];
        if (tr.matched_this_frame || tr.class_id != d.class_id) {
          continue;
        }
        const float iou = ComputeIoU(tr.x0, tr.y0, tr.x1, tr.y1, d.x0, d.y0, d.x1, d.y1);
        if (iou >= cfg_.iou_threshold) {
          pairs_.push_back(MatchPair{di, ti, iou});
        }
      }
    }

    if (pairs_.empty()) {
      return;
    }

    // Assign highest-IoU pairs first to avoid detection-order ID swaps on crossing objects.
    std::sort(
      pairs_.begin(), pairs_.end(),
      [](const MatchPair & a, const MatchPair & b) {return a.iou > b.iou;});

    const float a = cfg_.alpha;
    const float one_minus_a = 1.0F - a;
    const float b = cfg_.beta;

    for (const auto & p : pairs_) {
      if (det_used_[p.det_idx] || tracks_[p.track_idx].matched_this_frame) {
        continue;
      }
      const auto & d = detections[p.det_idx];
      auto & tr = tracks_[p.track_idx];

      const float pred_cx = 0.5F * (tr.x0 + tr.x1);
      const float pred_cy = 0.5F * (tr.y0 + tr.y1);
      const float meas_cx = 0.5F * (d.x0 + d.x1);
      const float meas_cy = 0.5F * (d.y0 + d.y1);

      const float dt_frames = static_cast<float>(std::max(1, tr.missed));
      const float rx = meas_cx - pred_cx;
      const float ry = meas_cy - pred_cy;
      if (tr.hits == 1) {
        tr.vx = rx / dt_frames;
        tr.vy = ry / dt_frames;
      } else {
        tr.vx += b * (rx / dt_frames);
        tr.vy += b * (ry / dt_frames);
      }

      tr.x0 = a * d.x0 + one_minus_a * tr.x0;
      tr.y0 = a * d.y0 + one_minus_a * tr.y0;
      tr.x1 = a * d.x1 + one_minus_a * tr.x1;
      tr.y1 = a * d.y1 + one_minus_a * tr.y1;
      tr.score = a * d.score + one_minus_a * tr.score;
      tr.hits += 1;
      tr.missed = 0;
      tr.matched_this_frame = true;
      if (high_only) {
        tr.spawned_low = false;
      }
      det_used_[p.det_idx] = 1;
    }
  }

  static TrackerConfig SanitizeConfig(TrackerConfig cfg) noexcept
  {
    cfg.iou_threshold = std::isfinite(cfg.iou_threshold)
      ? std::clamp(cfg.iou_threshold, 0.0F, 1.0F) : 0.30F;
    cfg.min_hits = std::max(1, cfg.min_hits);
    cfg.max_missed = std::max(0, cfg.max_missed);
    cfg.alpha = std::isfinite(cfg.alpha) ? std::clamp(cfg.alpha, 0.05F, 1.0F) : 0.65F;
    cfg.beta = std::isfinite(cfg.beta) ? std::clamp(cfg.beta, 0.0F, 1.0F) : 0.25F;
    cfg.high_score_thres = std::isfinite(cfg.high_score_thres)
      ? std::clamp(cfg.high_score_thres, 0.0F, 1.0F) : 0.40F;
    cfg.low_spawn_thres = std::isfinite(cfg.low_spawn_thres)
      ? std::clamp(cfg.low_spawn_thres, 0.0F, cfg.high_score_thres) : 0.22F;
    cfg.low_score_min_hits =
      cfg.low_score_min_hits > 0
        ? std::max(std::max(2, cfg.min_hits), cfg.low_score_min_hits)
        : 0;
    cfg.missed_vel_damping = std::isfinite(cfg.missed_vel_damping)
      ? std::clamp(cfg.missed_vel_damping, 0.0F, 1.0F) : 0.80F;
    return cfg;
  }

  TrackerConfig cfg_;
  std::vector<TrackState> tracks_;
  std::vector<uint8_t> det_used_;
  std::vector<MatchPair> pairs_;
  uint64_t next_id_ = 1;
};

}  // namespace umeonigiri_vision
