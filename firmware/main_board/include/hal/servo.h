#pragma once

#include <stdint.h>

namespace meister {
namespace hal {

class IServoChannel {
 public:
  virtual ~IServoChannel() = default;
  virtual bool begin() = 0;
  // angleTenths: 0.1 deg (steering -900..900, arm 0..1800)
  virtual bool setAngleTenths(int16_t angleTenths) = 0;
  virtual void neutral() = 0;
};

}  // namespace hal
}  // namespace meister
