#pragma once

#include <stdint.h>

namespace meister {

class Feedback {
 public:
  void tick(uint8_t errorFlags);

 private:
  uint32_t lastSendMs_ = 0;
};

}  // namespace meister
