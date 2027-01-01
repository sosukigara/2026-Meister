#pragma once

#include <algorithm>
#include <array>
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
  float alpha = 0.65F;              // Alpha-beta position/size gain (fast motion)
  float beta = 0.25F;               // Alpha-beta velocity gain
  float high_score_thres = 0.40F;   // Stage-1 high-confidence threshold (ByteTrack)
  float low_spawn_thres = 0.22F;    // Minimum score for temporal-consensus tentative track spawn
  int low_score_min_hits = 4;       // Consecutive hits required to promote a low-score tentative track
  float missed_vel_damping = 0.80F; // Velocity decay per missed frame to prevent occlusion runaway
  float cross_class_match_iou = 0.65F;  // Stage-3 fallback match IoU across classes (<=0 disables)
  float class_vote_decay = 0.75F;       // Per-frame decay factor for class confidence votes
  float class_switch_margin = 0.15F;    // Required relative vote lead to switch a track's class label
  bool adaptive_smoothing = true;       // Lower EMA gain under small sub-deadzone jitter
  float min_alpha = 0.20F;              // Minimum EMA gain for nearly stationary boxes
  float jitter_deadzone_px = 6.0F;      // Motion threshold [px] where gain ramps from min_alpha to alpha
  float missed_score_decay = 0.85F;     // Output score decay per missed frame (dampens ghosts)
  int max_emit_missed = -1;             // Max missed frames still emitted (-1 = emit up to max_missed)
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

// ByteTrack-style multi-object tracker with:
// - global best-pair IoU matching (same-class Stage 1/2 + high-IoU cross-class Stage 3)
// - hysteresis class voting (stops single-frame misclassification flicker & ID splits)
// - velocity-adaptive EMA smoothing (damps static box jitter without lag on motion)
// - missed-frame score decay and optional emit gating (suppresses stale ghosts)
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
      cfg_.low_spawn_thres = std::min(cfg_.low_spawn_thres, cfg_.high_score_thres);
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

    MatchStage(detections, /*high_only=*/ true, /*allow_cross_class=*/ false);
    MatchStage(detections, /*high_only=*/ false, /*allow_cross_class=*/ false);
    if (cfg_.cross_class_match_iou > 0.0F) {
      MatchStage(detections, /*high_only=*/ false, /*allow_cross_class=*/ true);
    }

    for (size_t i = 0; i < detections.size(); ++i) {
      if (det_used_[i]) {
        continue;
      }
      const auto & d = detections[i];
      const bool is_low = (d.score < cfg_.high_score_thres);
      if (is_low) {
        // Temporal consensus promotion: always enforce regardless of min_hits so min_hits=1
        // never leaks single-frame low-score noise.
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
      tr.votes[0] = ClassVote{d.class_id, d.score, true};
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

    const int emit_limit = (cfg_.max_emit_missed >= 0) ? cfg_.max_emit_missed : cfg_.max_missed;
    std::vector<TrackedBox> out;
    out.reserve(tracks_.size());
    for (const auto & tr : tracks_) {
      const int req_hits = tr.spawned_low ? cfg_.low_score_min_hits : cfg_.min_hits;
      if (tr.hits >= req_hits && tr.missed <= emit_limit) {
        TrackedBox b{};
        b.track_id = tr.id;
        b.x0 = tr.x0;
        b.y0 = tr.y0;
        b.x1 = tr.x1;
        b.y1 = tr.y1;
        b.score = (tr.missed > 0)
          ? (tr.score * std::pow(cfg_.missed_score_decay, static_cast<float>(tr.missed)))
          : tr.score;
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
  static constexpr size_t kMaxClassVotes = 4;

  struct ClassVote
  {
    int class_id = 0;
    float weight = 0.0F;
    bool valid = false;
  };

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
    std::array<ClassVote, kMaxClassVotes> votes{};
  };

  struct MatchPair
  {
    size_t det_idx = 0;
    size_t track_idx = 0;
    float iou = 0.0F;
  };

  void UpdateClassVote(TrackState & tr, int class_id, float score) noexcept
  {
    const float decay = cfg_.class_vote_decay;
    int match_slot = -1;
    int free_slot = -1;
    int weakest_slot = 0;
    for (size_t i = 0; i < kMaxClassVotes; ++i) {
      if (tr.votes[i].valid) {
        tr.votes[i].weight *= decay;
        if (tr.votes[i].class_id == class_id) {
          match_slot = static_cast<int>(i);
        }
        if (!tr.votes[weakest_slot].valid || tr.votes[i].weight < tr.votes[weakest_slot].weight) {
          weakest_slot = static_cast<int>(i);
        }
      } else if (free_slot < 0) {
        free_slot = static_cast<int>(i);
      }
    }

    const int slot = (match_slot >= 0) ? match_slot : (free_slot >= 0 ? free_slot : weakest_slot);
    if (match_slot >= 0) {
      tr.votes[slot].weight += score;
    } else {
      tr.votes[slot] = ClassVote{class_id, score, true};
    }

    float cur_weight = 0.0F;
    int best_class = tr.class_id;
    float best_weight = 0.0F;
    for (const auto & v : tr.votes) {
      if (!v.valid) {
        continue;
      }
      if (v.class_id == tr.class_id) {
        cur_weight = v.weight;
      }
      if (v.weight > best_weight) {
        best_weight = v.weight;
        best_class = v.class_id;
      }
    }
    // Require margin above current class weight before relabeling to kill 1-frame flicker.
    if (best_class != tr.class_id &&
        best_weight > cur_weight * (1.0F + cfg_.class_switch_margin) + 1e-4F) {
      tr.class_id = best_class;
    }
  }

  void MatchStage(
    const std::vector<TrackInputBox> & detections,
    bool high_only,
    bool allow_cross_class)
  {
    pairs_.clear();
    const float iou_thres = allow_cross_class ? cfg_.cross_class_match_iou : cfg_.iou_threshold;
    for (size_t di = 0; di < detections.size(); ++di) {
      if (det_used_[di]) {
        continue;
      }
      const auto & d = detections[di];
      if (!allow_cross_class) {
        if (high_only && d.score < cfg_.high_score_thres) {
          continue;
        }
        if (!high_only && d.score >= cfg_.high_score_thres) {
          continue;
        }
      } else if (d.score < cfg_.low_spawn_thres) {
        continue;
      }

      for (size_t ti = 0; ti < tracks_.size(); ++ti) {
        const auto & tr = tracks_[ti];
        if (tr.matched_this_frame) {
          continue;
        }
        if (!allow_cross_class && tr.class_id != d.class_id) {
          continue;
        }
        if (allow_cross_class && tr.class_id == d.class_id) {
          continue;
        }
        const float iou = ComputeIoU(tr.x0, tr.y0, tr.x1, tr.y1, d.x0, d.y0, d.x1, d.y1);
        if (iou >= iou_thres) {
          pairs_.push_back(MatchPair{di, ti, iou});
        }
      }
    }

    if (pairs_.empty()) {
      return;
    }

    std::sort(
      pairs_.begin(), pairs_.end(),
      [](const MatchPair & a, const MatchPair & b) {return a.iou > b.iou;});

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

      float a = cfg_.alpha;
      if (cfg_.adaptive_smoothing && cfg_.jitter_deadzone_px > 0.0F) {
        const float dw = std::abs((d.x1 - d.x0) - (tr.x1 - tr.x0));
        const float dh = std::abs((d.y1 - d.y0) - (tr.y1 - tr.y0));
        const float motion = std::max({std::hypot(rx, ry), 0.5F * dw, 0.5F * dh});
        const float t = std::clamp(motion / cfg_.jitter_deadzone_px, 0.0F, 1.0F);
        a = cfg_.min_alpha + t * (cfg_.alpha - cfg_.min_alpha);
      }
      const float one_minus_a = 1.0F - a;

      tr.x0 = a * d.x0 + one_minus_a * tr.x0;
      tr.y0 = a * d.y0 + one_minus_a * tr.y0;
      tr.x1 = a * d.x1 + one_minus_a * tr.x1;
      tr.y1 = a * d.y1 + one_minus_a * tr.y1;
      tr.score = cfg_.alpha * d.score + (1.0F - cfg_.alpha) * tr.score;
      tr.hits += 1;
      tr.missed = 0;
      tr.matched_this_frame = true;
      if (d.score >= cfg_.high_score_thres) {
        tr.spawned_low = false;
      }
      UpdateClassVote(tr, d.class_id, d.score);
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
    cfg.cross_class_match_iou = std::isfinite(cfg.cross_class_match_iou)
      ? std::clamp(cfg.cross_class_match_iou, 0.0F, 1.0F) : 0.65F;
    cfg.class_vote_decay = std::isfinite(cfg.class_vote_decay)
      ? std::clamp(cfg.class_vote_decay, 0.0F, 0.99F) : 0.75F;
    cfg.class_switch_margin = std::isfinite(cfg.class_switch_margin)
      ? std::clamp(cfg.class_switch_margin, 0.0F, 5.0F) : 0.15F;
    cfg.min_alpha = std::isfinite(cfg.min_alpha)
      ? std::clamp(cfg.min_alpha, 0.05F, cfg.alpha) : std::min(0.20F, cfg.alpha);
    cfg.jitter_deadzone_px = std::isfinite(cfg.jitter_deadzone_px)
      ? std::max(0.0F, cfg.jitter_deadzone_px) : 6.0F;
    cfg.missed_score_decay = std::isfinite(cfg.missed_score_decay)
      ? std::clamp(cfg.missed_score_decay, 0.1F, 1.0F) : 0.85F;
    cfg.max_emit_missed = (cfg.max_emit_missed < 0) ? -1 : cfg.max_emit_missed;
    return cfg;
  }

  TrackerConfig cfg_;
  std::vector<TrackState> tracks_;
  std::vector<uint8_t> det_used_;
  std::vector<MatchPair> pairs_;
  uint64_t next_id_ = 1;
};

}  // namespace umeonigiri_vision
