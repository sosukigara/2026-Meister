#pragma once

#include <stdint.h>

namespace meister {

// Separate from Feedback because IMU runs at 20 Hz and uses non-blocking init/retry.
class ImuReporter {
 public:
  void begin();

  void tick();
  bool ok() const;

 private:
  uint32_t lastSendMs_ = 0;
  uint8_t txSeq_ = 0;
  uint32_t lastRetryMs_ = 0;
  bool initializing_ = false;
  bool ok_ = false;
};

}  // namespace meister
