#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hal/generated_config.h"

namespace meister {
namespace proto {

constexpr uint8_t kHeaderByte = 0xA5;

enum TypeId : uint8_t {
  kTypeUnknown       = 0x00,
  kCmdMotorVelocity  = 0x01,
  kCmdSteeringAngle  = 0x02,
  kCmdArmAngle       = 0x03,
  kCmdGripper        = 0x04,
  kCmdRockerAngle    = 0x05,
  kCmdEstop          = 0x06,
  kFbState           = 0x81,
  kFbError           = 0x82,
  kFbImu             = 0x83,
  kFbArmAngle        = 0x84,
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
};

enum FbErrorFlags : uint8_t {
  kFbStateNormal   = 0x00,
  kFbErrorMotor    = 0x01,
  kFbErrorServo    = 0x02,
  kFbErrorSensor   = 0x04,
  kFbErrorProtocol = 0x08,
};

constexpr size_t kPayloadMotorVelocity = kNumDriveMotors * sizeof(int16_t);   // 12
constexpr size_t kPayloadSteeringAngle = kNumSteeringServos * sizeof(int16_t); // 12
constexpr size_t kPayloadArmAngle      = kNumArmServos * sizeof(int16_t);      // 8
constexpr size_t kPayloadGripper       = 1;
constexpr size_t kPayloadRockerAngle   = kNumRockerAxes * sizeof(int16_t);     // 8
constexpr size_t kPayloadEstop         = 1;                                    // 1
constexpr size_t kPayloadState         = kNumDriveMotors * sizeof(int16_t) + 2; // 14
constexpr size_t kPayloadError         = 1;
constexpr size_t kPayloadImu           = sizeof(int16_t) + 1;  // yaw(2) + calib(1)
constexpr size_t kPayloadArmFeedback   = kNumArmServos * sizeof(int16_t);  // 8

constexpr size_t kMaxPayloadSize = kPayloadState;             // 14
constexpr size_t kMaxFrameSize   = 1 + 1 + kMaxPayloadSize + 1;  // 17

inline constexpr size_t PayloadSize(TypeId type) {
  switch (type) {
    case kCmdMotorVelocity: return kPayloadMotorVelocity;
    case kCmdSteeringAngle: return kPayloadSteeringAngle;
    case kCmdArmAngle:      return kPayloadArmAngle;
    case kCmdGripper:       return kPayloadGripper;
    case kCmdRockerAngle:   return kPayloadRockerAngle;
    case kCmdEstop:         return kPayloadEstop;
    case kFbState:          return kPayloadState;
    case kFbError:          return kPayloadError;
    case kFbImu:            return kPayloadImu;
    case kFbArmAngle:       return kPayloadArmFeedback;
    default:                return 0;
  }
}

inline constexpr size_t FrameSize(TypeId type) {
  return 1 + 1 + PayloadSize(type) + 1;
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
  uint8_t payload[kMaxPayloadSize] = {};
  size_t payloadSize = 0;
  size_t frameSize = 0;
};

uint8_t ComputeChecksum(const uint8_t* data, size_t len);

// Valid frame has XOR of all bytes == 0.
bool CheckChecksum(const uint8_t* frame, size_t frameSize);

size_t EncodeMotorVelocity(uint8_t* buf, size_t cap, const int16_t (&vel)[kNumDriveMotors]);
size_t EncodeSteeringAngle(uint8_t* buf, size_t cap, const int16_t (&angle)[kNumSteeringServos]);
size_t EncodeArmAngle(uint8_t* buf, size_t cap, const int16_t (&angle)[kNumArmServos]);
size_t EncodeGripper(uint8_t* buf, size_t cap, GripperCommand cmd);
size_t EncodeRockerAngle(uint8_t* buf, size_t cap, const int16_t (&angle)[kNumRockerAxes]);
size_t EncodeEstop(uint8_t* buf, size_t cap, uint8_t reason = 1);
size_t EncodeState(uint8_t* buf, size_t cap, const int16_t (&encoder)[kNumDriveMotors],
                   uint8_t state, uint8_t errorFlags);
size_t EncodeError(uint8_t* buf, size_t cap, uint8_t errorCode);
// yawTenths: BNO055 heading in 0.1 deg (0..3600); calib: raw CALIB_STAT byte.
size_t EncodeImu(uint8_t* buf, size_t cap, int16_t yawTenths, uint8_t calib);
// angle: 0.1 deg feedback for J1..J4; negative value (< 0) marks open-loop axis (no sensor).
size_t EncodeArmFeedback(uint8_t* buf, size_t cap, const int16_t (&angle)[kNumArmServos]);

ParseResult ParseFrame(const uint8_t* data, size_t len, Frame* out);

int16_t FrameGetInt16(const Frame& frame, size_t offset);
uint8_t FrameGetU8(const Frame& frame, size_t offset);

// Stateful byte-stream decoder with sliding resync on bad checksum/type.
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
