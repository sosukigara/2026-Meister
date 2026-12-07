// SPDX-License-Identifier: MIT
#ifndef MEISTER_VISION_PUBLISH_RATE_GATE_HPP_
#define MEISTER_VISION_PUBLISH_RATE_GATE_HPP_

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

}  // namespace umeonigiri_vision

#endif  // MEISTER_VISION_PUBLISH_RATE_GATE_HPP_
