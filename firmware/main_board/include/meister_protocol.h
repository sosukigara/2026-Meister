#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hal/generated_config.h"

namespace meister {
namespace proto {

// Protocol v2: [0xA5][0x5A][TypeId][Seq][Payload...][CRC-8/MAXIM]
// CRC covers TypeId, Seq and Payload (bytes 2 .. frameSize-2).
constexpr uint8_t kHeaderByte = 0xA5;
constexpr uint8_t kHeaderByte2 = 0x5A;
constexpr uint8_t kProtocolVersion = 2;

enum TypeId : uint8_t {
  kTypeUnknown       = 0x00,
  kCmdSteeringAngle  = 0x02,
  kCmdArmAngle       = 0x03,
  kCmdGripper        = 0x04,
  kCmdRockerAngle    = 0x05,
  kCmdEstop          = 0x06,
  kCmdHeartbeat      = 0x07,
  kFbState           = 0x81,
  kFbError           = 0x82,
  kFbImu             = 0x83,  // legacy BNO055 path (MSTE_ENABLE_IMU=1)
  kFbArmAngle        = 0x84,
  kFbSteerAngle      = 0x85,
  kFbServoHealth     = 0x86,
};

using config::kNumDriveMotors;
using config::kNumSteeringServos;
using config::kNumArmServos;
using config::kNumGripperServos;
using config::kNumRockerAxes;
using config::kMinVelocity;
using config::kMaxVelocity;
using config::kMinSteering;
using config::kMaxSteering;
using config::kMinArmAngle;
using config::kMaxArmAngle;
using config::kMinRocker;
using config::kMaxRocker;
using config::kMinShoulder;
using config::kMaxShoulder;

enum GripperCommand : uint8_t {
  kGripperClose = 0x00,
  kGripperOpen  = 0x01,
  kGripperStop  = 0x02,
  kGripperAngle = 0x03,
};

enum EstopSource : uint8_t {
  kEstopSourceUnknown  = 0x00,
  kEstopSourceOperator = 0x01,
  kEstopSourceFoc      = 0x02,
  kEstopSourceMain     = 0x04,
  kEstopSourceHw       = 0x08,
};

// stateFlags bits in kFbState (byte 0). Previously always sent as 0.
enum FbStateFlags : uint8_t {
  kStateEstop            = 0x01,  // software E-STOP is latched (estopReason != 0)
  kStateHeartbeatOk      = 0x02,  // PC heartbeat seen within the timeout
  kStateArmedRequested   = 0x04,  // heartbeat bit0 (armed_req) was set
  kStateHeartbeatTimeout = 0x08,  // PC heartbeat timed out; board is in deadman failsafe
  kStateProtocolError    = 0x10,  // invalid RX frame observed recently
  kStateServoReady       = 0x20,  // bus/PWM servo init succeeded at boot
};

enum FbErrorFlags : uint8_t {
  kFbStateNormal   = 0x00,
  kFbErrorMotor    = 0x01,
  kFbErrorServo    = 0x02,
  kFbErrorSensor   = 0x04,
  kFbErrorProtocol = 0x08,
};

constexpr size_t kPayloadSteeringAngle = kNumSteeringServos * sizeof(int16_t);  // 8
constexpr size_t kPayloadArmAngle      = kNumArmServos * sizeof(int16_t);       // 8
constexpr size_t kPayloadGripper       = 1 + sizeof(int16_t);                   // 3
constexpr size_t kPayloadRockerAngle   = kNumRockerAxes * sizeof(int16_t);      // 8
constexpr size_t kPayloadEstop         = 2;                                     // engage + source
constexpr size_t kPayloadHeartbeat     = sizeof(uint32_t) + 1;                  // 5
constexpr size_t kPayloadState         = 1 + 1 + 1 + 1 + 2 + 2 + 4;             // 12
constexpr size_t kPayloadError         = 1 + 1 + sizeof(int16_t);               // 4
constexpr size_t kPayloadImu           = 3 * sizeof(int16_t) + 1;               // 7 (yaw, calib, roll, pitch)
constexpr size_t kPayloadArmFeedback   = kNumArmServos * sizeof(int16_t);       // 8
constexpr size_t kPayloadSteerFeedback = kNumSteeringServos * sizeof(int16_t);  // 8
constexpr size_t kPayloadServoHealth   = 1 + 2 + 2 + 1 + 1 + 1;                 // 8

constexpr size_t kMaxPayloadSize = kPayloadState;                       // 12
constexpr size_t kMaxFrameSize   = 2 + 1 + 1 + kMaxPayloadSize + 1;     // 17

inline constexpr size_t PayloadSize(TypeId type) {
  switch (type) {
    case kCmdSteeringAngle: return kPayloadSteeringAngle;
    case kCmdArmAngle:      return kPayloadArmAngle;
    case kCmdGripper:       return kPayloadGripper;
    case kCmdRockerAngle:   return kPayloadRockerAngle;
    case kCmdEstop:         return kPayloadEstop;
    case kCmdHeartbeat:     return kPayloadHeartbeat;
    case kFbState:          return kPayloadState;
    case kFbError:          return kPayloadError;
    case kFbImu:            return kPayloadImu;
    case kFbArmAngle:       return kPayloadArmFeedback;
    case kFbSteerAngle:     return kPayloadSteerFeedback;
    case kFbServoHealth:    return kPayloadServoHealth;
    default:                return 0;
  }
}

inline constexpr size_t FrameSize(TypeId type) {
  return 2 + 1 + 1 + PayloadSize(type) + 1;
}

enum class ParseResult : uint8_t {
  kOk,
  kBadHeader,
  kBadChecksum,
  kUnknownType,
  kNeedMore,
};

inline const char* ParseResultName(ParseResult r) {
  switch (r) {
    case ParseResult::kOk:          return "ok";
    case ParseResult::kBadHeader:   return "bad header";
    case ParseResult::kBadChecksum: return "bad checksum";
    case ParseResult::kUnknownType: return "unknown type";
    case ParseResult::kNeedMore:    return "need more data";
    default:                        return "?";
  }
}

struct Frame {
  TypeId type = kTypeUnknown;
  uint8_t seq = 0;
  uint8_t payload[kMaxPayloadSize] = {};
  size_t payloadSize = 0;
  size_t frameSize = 0;
};

// CRC-8/MAXIM: poly 0x31 (reflected 0x8C), init 0x00.
uint8_t Crc8Maxim(const uint8_t* data, size_t len);
uint8_t ComputeChecksum(const uint8_t* data, size_t len);
bool CheckChecksum(const uint8_t* frame, size_t frameSize);

size_t EncodeSteeringAngle(uint8_t* buf, size_t cap, uint8_t seq,
                           const int16_t (&angle)[kNumSteeringServos]);
size_t EncodeArmAngle(uint8_t* buf, size_t cap, uint8_t seq,
                      const int16_t (&angle)[kNumArmServos]);
size_t EncodeGripper(uint8_t* buf, size_t cap, uint8_t seq, GripperCommand cmd,
                     int16_t angleTenths = 0);
size_t EncodeRockerAngle(uint8_t* buf, size_t cap, uint8_t seq,
                         const int16_t (&angle)[kNumRockerAxes]);
size_t EncodeEstop(uint8_t* buf, size_t cap, uint8_t seq, bool engage,
                   uint8_t sourceMask = kEstopSourceUnknown);
size_t EncodeHeartbeat(uint8_t* buf, size_t cap, uint8_t seq, uint32_t uptimeMs,
                       uint8_t flags = 0);
size_t EncodeState(uint8_t* buf, size_t cap, uint8_t seq, uint8_t stateFlags,
                   uint8_t errorFlags, uint8_t estopReason = 0, uint8_t lastRxSeq = 0,
                   uint16_t rxCrcErr = 0, uint16_t busErrCnt = 0, uint32_t uptimeMs = 0);
size_t EncodeError(uint8_t* buf, size_t cap, uint8_t seq, uint8_t errorCode,
                   uint8_t detailId = 0, int16_t detailVal = 0);
size_t EncodeImu(uint8_t* buf, size_t cap, uint8_t seq, int16_t yawTenths, uint8_t calib,
                 int16_t rollTenths = 0, int16_t pitchTenths = 0);
size_t EncodeArmFeedback(uint8_t* buf, size_t cap, uint8_t seq,
                         const int16_t (&angle)[kNumArmServos]);
size_t EncodeSteerFeedback(uint8_t* buf, size_t cap, uint8_t seq,
                           const int16_t (&angle)[kNumSteeringServos]);
size_t EncodeServoHealth(uint8_t* buf, size_t cap, uint8_t seq, uint8_t servoId,
                         int16_t posTenths, int16_t loadPermille, uint8_t voltDv,
                         uint8_t tempC, uint8_t hwError);

ParseResult ParseFrame(const uint8_t* data, size_t len, Frame* out);

int16_t FrameGetInt16(const Frame& frame, size_t offset);
uint16_t FrameGetU16(const Frame& frame, size_t offset);
uint32_t FrameGetU32(const Frame& frame, size_t offset);
uint8_t FrameGetU8(const Frame& frame, size_t offset);

// Stateful byte-stream decoder with 2-byte header sync and 1-byte slide resync.
class StreamDecoder {
 public:
  bool feedByte(uint8_t byte, Frame* out);
  uint32_t errorCount() const { return errorCount_; }
  void reset();

 private:
  void incrementError();
  void resyncAfterError();

  uint8_t buf_[kMaxFrameSize] = {};
  size_t len_ = 0;
  uint32_t errorCount_ = 0;
};

}  // namespace proto
}  // namespace meister
