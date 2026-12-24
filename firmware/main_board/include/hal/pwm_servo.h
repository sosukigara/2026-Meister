#pragma once

#include <stdint.h>

#include "hal/servo.h"

namespace meister {
namespace hal {

class PwmServoChannel : public IServoChannel {
 public:
  // pin < 0 marks an unconnected channel (begin/setAngleTenths succeed as no-op).
  PwmServoChannel(int8_t pin, int16_t rangeMinTenths, int16_t rangeMaxTenths,
                  uint16_t minUs = 1000, uint16_t maxUs = 2000,
                  uint32_t freqHz = 50, uint8_t resolutionBits = 16);

  bool begin() override;
  bool setAngleTenths(int16_t tenths) override;
  void neutral() override;
  void disable();
  void resume();

 private:
  int8_t pin_;
  int16_t rangeMinTenths_;
  int16_t rangeMaxTenths_;
  uint16_t minUs_;
  uint16_t maxUs_;
  uint32_t freqHz_;
  uint8_t resolutionBits_;
  bool attached_ = false;
  bool has_duty_ = false;
  uint32_t last_duty_ = 0;
  uint32_t last_write_us_ = 0;
};

}  // namespace hal
}  // namespace meister
