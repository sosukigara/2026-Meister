#pragma once

#include <stdint.h>

namespace meister {

class Arm;

class Feedback {
 public:
  void tick(uint8_t errorFlags, Arm* arm = nullptr);

 private:
  uint32_t lastSendMs_ = 0;
};

}  // namespace meister
