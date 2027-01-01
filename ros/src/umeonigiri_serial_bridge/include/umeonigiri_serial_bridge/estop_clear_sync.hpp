#pragma once

#include <atomic>
#include <cstdint>

namespace umeonigiri_serial_bridge {

inline bool IsSequenceAtOrAfter(uint8_t observed, uint8_t expected) noexcept {
  const uint8_t delta = static_cast<uint8_t>(observed - expected);
  return delta < 0x80U;
}

inline bool DeferEstopFeedback(uint8_t last_rx_seq, uint8_t clear_seq,
                               double now_s, double clear_time_s) noexcept {
  constexpr double kClearAckTimeoutS = 1.0;
  return now_s - clear_time_s < kClearAckTimeoutS &&
         !IsSequenceAtOrAfter(last_rx_seq, clear_seq);
}

/// Tracks the sequence number of the latest E-STOP clear command written to the main board.
class EstopFeedbackGate {
 public:
  void RecordClearSent(uint8_t clear_seq, double now_s) noexcept {
    clear_seq_.store(clear_seq, std::memory_order_release);
    clear_time_s_.store(now_s, std::memory_order_release);
    has_clear_.store(true, std::memory_order_release);
  }

  bool ShouldLatch(bool estop_active, uint8_t last_rx_seq, double now_s) const noexcept {
    if (!estop_active) {
      return false;
    }
    if (!has_clear_.load(std::memory_order_acquire)) {
      return true;
    }
    return !DeferEstopFeedback(last_rx_seq, clear_seq_.load(std::memory_order_acquire),
                               now_s, clear_time_s_.load(std::memory_order_acquire));
  }

 private:
  std::atomic<bool> has_clear_{false};
  std::atomic<uint8_t> clear_seq_{0};
  std::atomic<double> clear_time_s_{-1.0};
};

}  // namespace umeonigiri_serial_bridge
