// SPDX-License-Identifier: MIT
#ifndef MEISTER_VISION_PUBLISH_RATE_GATE_HPP_
#define MEISTER_VISION_PUBLISH_RATE_GATE_HPP_

#include <algorithm>
#include <cmath>

namespace umeonigiri_vision {

class PublishRateGate {
 public:
  explicit PublishRateGate(double max_hz)
      : period_s_((std::isfinite(max_hz) && max_hz > 0.0) ? 1.0 / max_hz : 0.0) {}

  bool Ready(double now_seconds) {
    if (!std::isfinite(now_seconds)) {
      return false;
    }
    if (period_s_ <= 0.0) {
      return true;
    }
    if (!has_last_ || now_seconds < last_seconds_ ||
        now_seconds - last_seconds_ >= period_s_) {
      last_seconds_ = now_seconds;
      has_last_ = true;
      return true;
    }
    return false;
  }

 private:
  double period_s_;
  bool has_last_ = false;
  double last_seconds_ = 0.0;
};

// Drift-free phase-accumulator pacer for discrete camera frames.
// USB cameras running slightly below nominal FPS (e.g. 29.5 fps -> 33.88 ms)
// cap a naive interval gate at 14.75 Hz; stepping deadlines by period_s_ and
// picking the frame nearest each deadline holds the exact target rate.
class PhaseRatePacer {
 public:
  explicit PhaseRatePacer(double target_hz)
      : period_s_((std::isfinite(target_hz) && target_hz > 0.0) ? 1.0 / target_hz : 0.0) {}

  void Reset() {
    has_last_input_ = false;
    has_deadline_ = false;
    est_input_period_s_ = 0.0;
  }

  bool Ready(double now_seconds) {
    if (!std::isfinite(now_seconds)) {
      return false;
    }
    if (period_s_ <= 0.0) {
      return true;
    }
    if (has_last_input_) {
      if (now_seconds < last_input_s_) {
        Reset();
      } else {
        const double dt = now_seconds - last_input_s_;
        if (dt >= 0.002 && dt <= 0.5) {
          if (est_input_period_s_ <= 0.0) {
            est_input_period_s_ = dt;
          } else {
            est_input_period_s_ = 0.8 * est_input_period_s_ + 0.2 * dt;
          }
        }
      }
    }
    last_input_s_ = now_seconds;
    has_last_input_ = true;

    if (!has_deadline_) {
      next_deadline_s_ = now_seconds + period_s_;
      has_deadline_ = true;
      return true;
    }

    const double lead = std::min(0.5 * est_input_period_s_, 0.45 * period_s_);
    if (now_seconds + lead >= next_deadline_s_) {
      next_deadline_s_ += period_s_;
      if (now_seconds - next_deadline_s_ > period_s_) {
        next_deadline_s_ = now_seconds + period_s_;
      }
      return true;
    }
    return false;
  }

 private:
  double period_s_;
  bool has_last_input_ = false;
  double last_input_s_ = 0.0;
  double est_input_period_s_ = 0.0;
  bool has_deadline_ = false;
  double next_deadline_s_ = 0.0;
};

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_PUBLISH_RATE_GATE_HPP_
