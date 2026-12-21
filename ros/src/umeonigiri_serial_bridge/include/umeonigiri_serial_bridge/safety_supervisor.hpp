#pragma once

#include <cstdint>

namespace umeonigiri_serial_bridge {

enum class SafetyState : uint8_t {
  kInit = 0,
  kDisarmed = 1,
  kArmed = 2,
  kEstopLatched = 3,
  kClearing = 4,
};

enum EstopTriggerSource : uint8_t {
  kSourceOperator = 0x01,
  kSourceFoc = 0x02,
  kSourceMainBoard = 0x04,
  kSourceHardware = 0x08,
  kSourceWatchdog = 0x10,
};

struct SafetySnapshot {
  SafetyState state = SafetyState::kInit;
  uint8_t active = 0;
  uint8_t reason = 0;
  uint8_t source = 0;
  bool can_clear = false;
};

/// Whole-system E-STOP supervisor state machine (≤ 50 ms reaction target).
/// Pure C++ so it can be unit tested without ROS, timers, or hardware.
class SafetySupervisor {
 public:
  void updateLinks(bool all_links_ok);
  void armIfReady(bool operator_arm, bool all_clear);
  void triggerEstop(uint8_t source, uint8_t reason);
  bool tryClear(bool all_clear);
  void notifyClearFailed();
  SafetySnapshot snapshot() const;

 private:
  SafetyState state_ = SafetyState::kInit;
  uint8_t last_reason_ = 0;
  uint8_t last_source_ = 0;
};

}  // namespace umeonigiri_serial_bridge
