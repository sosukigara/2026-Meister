#pragma once

#include <stddef.h>
#include <stdint.h>

#include "arm.h"
#include "base_chassis.h"
#include "meister_protocol.h"

namespace meister {

class CommandDispatch {
 public:
  void begin();

  void feedRxByte(uint8_t byte);
  uint8_t rxErrorFlags() const;

 private:
  void onFrameComplete(const uint8_t* data, size_t len);

  enum class RxState : uint8_t {
    kWaitHeader,
    kWaitType,
    kPayload,
    kChecksum,
  };

  BaseChassis chassis_;
  Arm arm_;

  RxState rxState_ = RxState::kWaitHeader;
  uint8_t rxBuf_[proto::kMaxFrameSize] = {};
  size_t rxIndex_ = 0;
  size_t rxPayloadLeft_ = 0;
  volatile uint32_t rxErrorCount_ = 0;
};

}  // namespace meister
