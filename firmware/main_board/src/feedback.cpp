#ifdef ARDUINO

#include "feedback.h"

#include <Arduino.h>

#include "arm.h"
#include "hal/proto_uart.h"
#include "meister_config.h"
#include "meister_protocol.h"

namespace meister {

void Feedback::tick(uint8_t errorFlags, Arm* arm) {
  constexpr uint32_t kIntervalMs = config::kFeedbackIntervalMsActive;
  const uint32_t now = millis();
  if (now - lastSendMs_ < kIntervalMs) {
    return;
  }
  // Fixed-step advance avoids cumulative jitter while catching up cleanly after long stalls.
  lastSendMs_ = (now - lastSendMs_ >= kIntervalMs * 2u) ? now : (lastSendMs_ + kIntervalMs);

  // Drive odometry is owned by the FOC motor boards; report zeroed encoders rather than
  // synthetic sawtooth values until real encoder feedback is wired to main_board.
  int16_t encoders[proto::kNumDriveMotors] = {0};

  uint8_t buf[proto::kMaxFrameSize];
  const size_t n = proto::EncodeState(buf, sizeof(buf), encoders, 0, errorFlags);
  if (n > 0) {
    const size_t written = hal::proto_uart::write(buf, n);
    if (written != n) {
      MSTE_LOG("[fb] short write %u/%u\n", static_cast<unsigned>(written),
               static_cast<unsigned>(n));
    }
  }

  if (arm != nullptr) {
    int16_t armTenths[proto::kNumArmServos] = {-1, -1, -1, -1};
    if (arm->pollAngleFeedback(armTenths)) {
      const size_t armBytes = proto::EncodeArmFeedback(buf, sizeof(buf), armTenths);
      if (armBytes > 0) {
        hal::proto_uart::write(buf, armBytes);
      }
    }
  }
}

}  // namespace meister

#endif  // ARDUINO
