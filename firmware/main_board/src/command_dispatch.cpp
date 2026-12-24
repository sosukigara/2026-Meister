#ifdef ARDUINO

#include "command_dispatch.h"

#include <Arduino.h>

#include "meister_config.h"

namespace meister {
namespace {

constexpr uint32_t kRxErrorLogIntervalMs = 1000;
constexpr uint32_t kProtocolErrorHoldMs = 2000;

}  // namespace

bool CommandDispatch::begin() {
  const bool chassisOk = chassis_.begin();
  const bool armOk = arm_.begin();
  servoInitOk_ = chassisOk && armOk;
  decoder_.reset();
  hasChassisCommand_ = false;
  chassisTimedOut_ = false;
  lastChassisCmdMs_ = 0;
  hasArmCommand_ = false;
  armTimedOut_ = false;
  lastArmCmdMs_ = 0;
  hasGripperCommand_ = false;
  gripperTimedOut_ = false;
  lastGripperCmdMs_ = 0;
  hasRockerCommand_ = false;
  rockerTimedOut_ = false;
  lastRockerCmdMs_ = 0;
  estopActive_ = false;
  estopReason_ = 0;
  lastRxSeq_ = 0;
  hasRxSeq_ = false;
  armedRequested_ = false;
  lastHeartbeatMs_ = 0;
  heartbeatSeen_ = false;
  heartbeatTimedOut_ = false;
  protocolErrorActive_ = false;
  lastProtocolErrorMs_ = 0;
  hasLoggedRxError_ = false;
  lastRxErrorLogMs_ = 0;
  return servoInitOk_;
}

void CommandDispatch::feedRxByte(uint8_t byte, uint32_t nowMs) {
  const uint32_t prevErrors = decoder_.errorCount();
  proto::Frame frame;
  const bool decoded = decoder_.feedByte(byte, &frame);
  if (decoder_.errorCount() != prevErrors) {
    protocolErrorActive_ = true;
    lastProtocolErrorMs_ = nowMs;
    if (!hasLoggedRxError_ || nowMs - lastRxErrorLogMs_ >= kRxErrorLogIntervalMs) {
      hasLoggedRxError_ = true;
      lastRxErrorLogMs_ = nowMs;
      MSTE_LOG("[rx] invalid frame (count=%lu)\n",
               static_cast<unsigned long>(decoder_.errorCount()));
    }
  }
  if (decoded) {
    lastRxSeq_ = frame.seq;
    hasRxSeq_ = true;
    dispatchFrame(frame, nowMs);
  }
}

void CommandDispatch::dispatchFrame(const proto::Frame& frame, uint32_t nowMs) {
  using namespace proto;
  if (estopActive_ && frame.type != kCmdEstop && frame.type != kCmdHeartbeat) {
    return;
  }
  if (heartbeatTimedOut_ && frame.type != kCmdHeartbeat && frame.type != kCmdEstop) {
    return;
  }
  switch (frame.type) {
    case kCmdSteeringAngle: {
      int16_t angles[kNumSteeringServos];
      for (size_t i = 0; i < kNumSteeringServos; ++i) {
        angles[i] = FrameGetInt16(frame, i * 2);
      }
      chassis_.setSteering(angles);
      hasChassisCommand_ = true;
      chassisTimedOut_ = false;
      lastChassisCmdMs_ = nowMs;
      break;
    }

    case kCmdArmAngle: {
      int16_t angles[kNumArmServos];
      for (size_t i = 0; i < kNumArmServos; ++i) {
        angles[i] = FrameGetInt16(frame, i * 2);
      }
      arm_.setAngles(angles);
      hasArmCommand_ = true;
      armTimedOut_ = false;
      lastArmCmdMs_ = nowMs;
      break;
    }

    case kCmdGripper: {
      const uint8_t raw = FrameGetU8(frame, 0);
      if (raw > kGripperAngle) {
        protocolErrorActive_ = true;
        lastProtocolErrorMs_ = nowMs;
        break;
      }
      if (raw == kGripperAngle) {
        arm_.setGripperAngle(FrameGetInt16(frame, 1));
      } else {
        arm_.setGripperCommand(static_cast<GripperCommand>(raw));
      }
      hasGripperCommand_ = true;
      gripperTimedOut_ = false;
      lastGripperCmdMs_ = nowMs;
      break;
    }

    case kCmdRockerAngle: {
      int16_t angles[kNumRockerAxes];
      for (size_t i = 0; i < kNumRockerAxes; ++i) {
        angles[i] = FrameGetInt16(frame, i * 2);
      }
      chassis_.setRocker(angles);
      hasRockerCommand_ = true;
      rockerTimedOut_ = false;
      lastRockerCmdMs_ = nowMs;
      break;
    }

    case kCmdEstop: {
      const bool engage = (FrameGetU8(frame, 0) != 0);
      if (engage) {
        estopActive_ = true;
        // estopReason == 0 would make the PC treat the frame as "not in E-STOP".
        const uint8_t source = FrameGetU8(frame, 1);
        estopReason_ = (source != 0) ? source : proto::kEstopSourceOperator;
        chassis_.disableTorque();
        arm_.disableTorque();
        MSTE_LOG("[estop] software E-STOP active; bus servo torque disabled\n");
      } else if (estopActive_) {
        hasChassisCommand_ = false;
        chassisTimedOut_ = false;
        hasArmCommand_ = false;
        armTimedOut_ = false;
        hasGripperCommand_ = false;
        gripperTimedOut_ = false;
        hasRockerCommand_ = false;
        rockerTimedOut_ = false;
        hal::defaultStsBus().clearBusError();
        const bool chassisOk = chassis_.enableTorqueAtPresentPos();
        const bool armOk = arm_.enableTorqueAtPresentPos();
        if (chassisOk && armOk) {
          estopActive_ = false;
          estopReason_ = 0;
          MSTE_LOG("[estop] software E-STOP cleared; bus torque re-enabled at present pos\n");
        } else {
          // Roll back any partially re-enabled bus/PWM servos so E-STOP remains fail-safe.
          chassis_.disableTorque();
          arm_.disableTorque();
          estopActive_ = true;
          MSTE_LOG("[estop] failed to re-enable torque on all servos; rolled back and keeping E-STOP active\n");
        }
      }
      break;
    }

    case kCmdHeartbeat:
      lastHeartbeatMs_ = nowMs;
      heartbeatSeen_ = true;
      if (heartbeatTimedOut_) {
        heartbeatTimedOut_ = false;
        MSTE_LOG("[failsafe] heartbeat restored; commands accepted again\n");
      }
      armedRequested_ = (FrameGetU8(frame, 4) & 0x01u) != 0;
      break;

    default:
      // Ignore non-command frames (e.g. echoed kFb*) without refreshing failsafe watchdogs.
      return;
  }
}

void CommandDispatch::tick(uint32_t nowMs) {
  if (protocolErrorActive_ &&
      nowMs - lastProtocolErrorMs_ >= kProtocolErrorHoldMs) {
    protocolErrorActive_ = false;
  }
  if (estopActive_) {
    return;
  }
  if (heartbeatSeen_ && !heartbeatTimedOut_ &&
      nowMs - lastHeartbeatMs_ >= config::kCommandTimeoutMs) {
    heartbeatTimedOut_ = true;
    hasChassisCommand_ = false;
    chassisTimedOut_ = false;
    hasArmCommand_ = false;
    armTimedOut_ = false;
    hasGripperCommand_ = false;
    gripperTimedOut_ = false;
    hasRockerCommand_ = false;
    rockerTimedOut_ = false;
    chassis_.neutral();
    arm_.holdSafeState();
    MSTE_LOG("[failsafe] heartbeat timeout (%lu ms); chassis neutral, arm holding position\n",
             static_cast<unsigned long>(config::kCommandTimeoutMs));
  }
  if (hasChassisCommand_ && !chassisTimedOut_ &&
      nowMs - lastChassisCmdMs_ >= config::kCommandTimeoutMs) {
    chassisTimedOut_ = true;
    chassis_.neutral();
    MSTE_LOG("[failsafe] chassis command timeout (%lu ms); steering neutral\n",
             static_cast<unsigned long>(config::kCommandTimeoutMs));
  }
  if (hasArmCommand_ && !armTimedOut_ &&
      nowMs - lastArmCmdMs_ >= config::kCommandTimeoutMs) {
    armTimedOut_ = true;
    arm_.holdSafeState();
    MSTE_LOG("[failsafe] arm command timeout (%lu ms); holding present position\n",
             static_cast<unsigned long>(config::kCommandTimeoutMs));
  }
  if (hasGripperCommand_ && !gripperTimedOut_ &&
      nowMs - lastGripperCmdMs_ >= config::kCommandTimeoutMs) {
    // Gripper goal position is absolute and holds via servo torque; no periodic read/write
    // hold is issued on the 500 ms timeout (it stalled the shared bus and could crush objects).
    gripperTimedOut_ = true;
    MSTE_LOG("[failsafe] gripper command timeout (%lu ms); absolute position hold\n",
             static_cast<unsigned long>(config::kCommandTimeoutMs));
  }
  if (hasRockerCommand_ && !rockerTimedOut_ &&
      nowMs - lastRockerCmdMs_ >= config::kCommandTimeoutMs) {
    rockerTimedOut_ = true;
    MSTE_LOG("[failsafe] rocker command timeout (%lu ms); holding posture\n",
             static_cast<unsigned long>(config::kCommandTimeoutMs));
  }
}

uint16_t CommandDispatch::rxCrcErr() const {
  const uint32_t count = decoder_.errorCount();
  return count > 0xFFFFu ? 0xFFFFu : static_cast<uint16_t>(count);
}

uint16_t CommandDispatch::busErrCnt() const {
  return hal::defaultStsBus().consecutiveFailures();
}

uint8_t CommandDispatch::stateFlags() const {
  uint8_t flags = proto::kFbStateNormal;
  if (estopActive_) {
    flags |= proto::kStateEstop;
  }
  if (heartbeatTimedOut_) {
    flags |= proto::kStateHeartbeatTimeout;
  } else if (heartbeatSeen_) {
    flags |= proto::kStateHeartbeatOk;
  }
  if (armedRequested_) {
    flags |= proto::kStateArmedRequested;
  }
  if (protocolErrorActive_) {
    flags |= proto::kStateProtocolError;
  }
  if (servoInitOk_) {
    flags |= proto::kStateServoReady;
  }
  return flags;
}

uint8_t CommandDispatch::errorFlags() const {
  uint8_t flags = proto::kFbStateNormal;
  if (protocolErrorActive_) {
    flags |= proto::kFbErrorProtocol;
  }
  if (!servoInitOk_ || estopActive_ || hal::defaultStsBus().hasBusError()) {
    flags |= proto::kFbErrorServo;
  }
  return flags;
}

}  // namespace meister

#endif  // ARDUINO
