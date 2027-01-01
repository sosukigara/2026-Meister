#pragma once

#include <cstdint>

namespace umeonigiri_serial_bridge {

inline bool IsSequenceAtOrAfter(uint8_t observed, uint8_t expected) noexcept {
  const uint8_t delta = static_cast<uint8_t>(observed - expected);
  return delta < 0x80U;
}

inline bool DeferEstopFeedback(uint8_t last_rx_seq, uint8_t clear_seq,
                               double now_s, double clear_time_s) noexcept {
  constexpr double kClearAckTimeoutS = 1.0;
  return now_s >= clear_time_s && now_s - clear_time_s < kClearAckTimeoutS &&
         !IsSequenceAtOrAfter(last_rx_seq, clear_seq);
}

}  // namespace umeonigiri_serial_bridge
