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
  Arm& arm() { return arm_; }

 private:
  void dispatchFrame(const proto::Frame& frame, uint32_t nowMs);

  BaseChassis chassis_;
  Arm arm_;
  proto::StreamDecoder decoder_;

  bool servoInitOk_ = true;
  bool hasChassisCommand_ = false;
  bool chassisTimedOut_ = false;
  uint32_t lastChassisCmdMs_ = 0;
  bool hasArmCommand_ = false;
  bool armTimedOut_ = false;
  uint32_t lastArmCmdMs_ = 0;
  bool hasGripperCommand_ = false;
  bool gripperTimedOut_ = false;
  uint32_t lastGripperCmdMs_ = 0;
  bool hasRockerCommand_ = false;
  bool rockerTimedOut_ = false;
  uint32_t lastRockerCmdMs_ = 0;
  bool estopActive_ = false;
  bool protocolErrorActive_ = false;
  uint32_t lastProtocolErrorMs_ = 0;
  bool hasLoggedRxError_ = false;
  uint32_t lastRxErrorLogMs_ = 0;
};

}  // namespace meister
