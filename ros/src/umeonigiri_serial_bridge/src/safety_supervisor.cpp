#include "umeonigiri_serial_bridge/safety_supervisor.hpp"

namespace umeonigiri_serial_bridge {

void SafetySupervisor::updateLinks(bool all_links_ok) {
  if (state_ == SafetyState::kInit && all_links_ok) {
    state_ = SafetyState::kDisarmed;
  }
}

void SafetySupervisor::armIfReady(bool operator_arm, bool all_clear) {
  if (state_ == SafetyState::kDisarmed && operator_arm && all_clear) {
    state_ = SafetyState::kArmed;
  }
}

void SafetySupervisor::triggerEstop(uint8_t source, uint8_t reason) {
  if (state_ == SafetyState::kEstopLatched) {
    return;
  }
  last_source_ = source;
  last_reason_ = reason;
  state_ = SafetyState::kEstopLatched;
}

bool SafetySupervisor::tryClear(bool all_clear) {
  if (state_ != SafetyState::kEstopLatched) {
    return false;
  }
  if (!all_clear) {
    return false;
  }
  state_ = SafetyState::kClearing;
  state_ = SafetyState::kDisarmed;
  last_source_ = 0;
  last_reason_ = 0;
  return true;
}

void SafetySupervisor::notifyClearFailed() {
  if (state_ == SafetyState::kClearing || state_ == SafetyState::kDisarmed) {
    state_ = SafetyState::kEstopLatched;
  }
}

SafetySnapshot SafetySupervisor::snapshot() const {
  SafetySnapshot s;
  s.state = state_;
  s.active = (state_ == SafetyState::kEstopLatched || state_ == SafetyState::kClearing) ? 1 : 0;
  s.reason = last_reason_;
  s.source = last_source_;
  s.can_clear = (state_ == SafetyState::kEstopLatched);
  return s;
}

}  // namespace umeonigiri_serial_bridge
