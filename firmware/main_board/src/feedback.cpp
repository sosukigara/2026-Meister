#ifdef ARDUINO

#include "feedback.h"

#include <Arduino.h>

#include "hal/proto_uart.h"
#include "meister_config.h"
#include "meister_protocol.h"

namespace meister {

void Feedback::tick(uint8_t errorFlags) {
  constexpr uint32_t kIntervalMs = config::kFeedbackIntervalMsActive;
  const uint32_t now = millis();
  if (now - lastSendMs_ < kIntervalMs) {
    return;
  }
  lastSendMs_ = now;

  // Drive odometry is owned by the FOC motor boards; report zeroed encoders rather than
  // synthetic sawtooth values until real encoder feedback is wired to main_board.
  int16_t encoders[proto::kNumDriveMotors] = {0};

  uint8_t buf[proto::kMaxFrameSize];
  const size_t n = proto::EncodeState(buf, sizeof(buf), encoders, 0, errorFlags);
  if (n == 0) {
    return;
  }
  const size_t written = hal::proto_uart::write(buf, n);
  if (written != n) {
    MSTE_LOG("[fb] short write %u/%u\n", static_cast<unsigned>(written),
             static_cast<unsigned>(n));
  }
}

}  // namespace meister

#endif  // ARDUINO
