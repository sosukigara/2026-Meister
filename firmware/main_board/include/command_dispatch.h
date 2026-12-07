#pragma once

#include <stddef.h>
#include <stdint.h>

#include "arm.h"
#include "base_chassis.h"
#include "meister_protocol.h"

namespace meister {

class CommandDispatch {
 public:
  bool begin();

  void feedRxByte(uint8_t byte, uint32_t nowMs);
  void tick(uint32_t nowMs);
  uint8_t errorFlags() const;

 private:
  void dispatchFrame(const proto::Frame& frame, uint32_t nowMs);

  BaseChassis chassis_;
  Arm arm_;
  proto::StreamDecoder decoder_;

  bool servoInitOk_ = true;
  bool hasValidCommand_ = false;
  bool timedOut_ = false;
  uint32_t lastCommandMs_ = 0;
  bool protocolErrorActive_ = false;
  uint32_t lastProtocolErrorMs_ = 0;
  bool hasLoggedRxError_ = false;
  uint32_t lastRxErrorLogMs_ = 0;
};

}  // namespace meister
