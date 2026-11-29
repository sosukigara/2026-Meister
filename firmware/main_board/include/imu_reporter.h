#pragma once

#include <stdint.h>

namespace meister {

// Separate from Feedback because IMU runs at 20 Hz and suppresses frames on I2C failure.
class ImuReporter {
 public:
  // Blocks up to ~700 ms for BNO055 reset when MSTE_ENABLE_IMU=1.
  void begin();

  void tick();
  bool ok() const;

 private:
  uint32_t lastSendMs_ = 0;
  uint32_t lastRetryMs_ = 0;
  bool ok_ = false;
};

}  // namespace meister
