#ifndef SL_ENCODER_GUARD_H
#define SL_ENCODER_GUARD_H

#include <cstdint>

#include "sl_control_math.h"

namespace sl_ctrl {

// AS5600 raw angle bytes carry no CRC; only the high byte's lower 4 bits are angle data.
bool as5600BytesValid(uint8_t hi, uint8_t lo);

// Shortest signed angular delta on the 12-bit AS5600 circle, in [-2048, 2048].
int16_t as5600ShortestDeltaCounts(uint16_t from, uint16_t to);

// Returns the index of the later sample in the first agreeing pair, or -1 if none agree within
// tolerance_counts (shortest angular distance).
int findConsistentAngleSample(const uint16_t* samples, int count, int tolerance_counts);

struct As5600TrackerConfig {
  float alpha;
  float beta;
  float max_counts_per_s;
  float delta_slack_counts;
  float residual_gate_rad;
};

struct As5600Sample {
  bool accepted = false;
  bool rejected_delta = false;
  bool rejected_residual = false;
  float angle_rad = 0.0f;
  float velocity_rad_s = 0.0f;
  uint16_t raw = 0;
};

struct As5600Stats {
  uint32_t i2c_failures = 0;
  uint32_t corrupt_reads = 0;
  uint32_t mismatch_ticks = 0;
  uint32_t jump_rejects = 0;
  uint32_t residual_rejects = 0;
  uint32_t recoveries = 0;
};

// Validates raw AS5600 samples before unwrapping so one noisy read cannot inject a fake turn
// or a velocity spike into odometry.
class As5600Tracker {
 public:
  explicit As5600Tracker(const As5600TrackerConfig& cfg);

  void seed(uint16_t raw, uint32_t now_ms);
  As5600Sample update(uint16_t raw, uint32_t now_ms);
  As5600Sample reseed(uint16_t raw, uint32_t now_ms);
  void resetOdometry(uint32_t now_ms);
  void setInvert(bool inv);
  void clearVelocity();

  bool invert() const { return invert_; }
  bool initialized() const { return initialized_; }
  uint16_t rawCounts() const { return prev_raw_; }
  float angleRad() const;
  float velocityRadS() const { return filter_.velocityRadS(); }

 private:
  As5600TrackerConfig cfg_;
  AlphaBetaFilter filter_;
  bool invert_ = false;
  bool initialized_ = false;
  uint16_t prev_raw_ = 0;
  int64_t raw_total_counts_ = 0;
  int64_t zero_offset_counts_ = 0;
  uint32_t prev_ms_ = 0;
  bool bootstrap_pending_ = true;
};

}  // namespace sl_ctrl

#endif  // SL_ENCODER_GUARD_H
