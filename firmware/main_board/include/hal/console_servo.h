#pragma once

#include <stdint.h>

#include "hal/servo.h"

namespace meister {
namespace hal {

class ConsoleServoChannel : public IServoChannel {
 public:
  ConsoleServoChannel(uint8_t pin, int16_t rangeMinTenths, int16_t rangeMaxTenths);

  bool begin() override;
  bool setAngleTenths(int16_t tenths) override;
  void neutral() override;

 private:
  char name_[16];
  int16_t rangeMinTenths_;
  int16_t rangeMaxTenths_;
};

}  // namespace hal
}  // namespace meister
