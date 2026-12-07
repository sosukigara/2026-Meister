#pragma once

#include <cmath>
#include <stddef.h>
#include <stdint.h>

namespace meister {
namespace feetech {

// Frame: [0xFF, 0xFF, id, length, instr/err, params..., checksum]
// total = length + 4; checksum = ~(sum(buf[2..total-2])) & 0xFF (not XOR).
constexpr uint8_t kHeader0 = 0xFF;
constexpr uint8_t kHeader1 = 0xFF;

constexpr size_t kOffsetId     = 2;
constexpr size_t kOffsetLength = 3;
constexpr size_t kOffsetCmd    = 4;  // TX: instruction, RX: error
constexpr size_t kOffsetParam0 = 5;

constexpr size_t kLengthFieldSize = 4;
constexpr size_t kMinPacketSize   = 6;
constexpr size_t kMaxPacketSize   = 250;

constexpr uint8_t kIdMin       = 0x01;
constexpr uint8_t kIdMax       = 0xFC;
constexpr uint8_t kIdBroadcast = 0xFE;

// Note: WRITE omits the length parameter byte (unlike READ).
enum Instruction : uint8_t {
  kInstPing      = 0x01,
  kInstRead      = 0x02,
  kInstWrite     = 0x03,
  kInstRegWrite  = 0x04,
  kInstAction    = 0x05,
  kInstSyncRead  = 0x82,
  kInstSyncWrite = 0x83,
};

enum ErrorBit : uint8_t {
  kErrVoltage     = 0x01,
  kErrAngle       = 0x02,
  kErrOverheat    = 0x04,
  kErrOverCurrent = 0x08,
  kErrOverload    = 0x20,
};

// TODO: confirm endianness on target STS3215 hardware.
enum class Endianness : uint8_t {
  kLittle = 0,
  kBig    = 1,
};
constexpr Endianness kEndianness = Endianness::kLittle;

// TODO: verify register map against hardware before enabling WRITE commands.
namespace reg {

constexpr bool kRegisterMapVerified = false;

constexpr uint8_t kAddrUnknown = 0xFF;

namespace eprom {
constexpr uint8_t kBaud         = 3;
constexpr uint8_t kMinVoltLimit = 5;   // 0.1 V
constexpr uint8_t kMaxVoltLimit = 6;   // 0.1 V
constexpr uint8_t kVirtualDiv   = 38;
constexpr uint8_t kTorqueEnable = 40;  // 0=off, 1=on
constexpr uint8_t kAcceleration = 41;
constexpr uint8_t kGoalPosL     = 42;
constexpr uint8_t kGoalPosH     = 43;
constexpr uint8_t kGoalSpeed    = 44;
constexpr uint8_t kGoalTime     = 46;
constexpr uint8_t kReturnDelay  = kAddrUnknown;  // unverified; do not use
}  // namespace eprom

namespace sram {
constexpr uint8_t kPresentVolt  = 55;  // 0.1 V
constexpr uint8_t kPresentPosL  = 56;
constexpr uint8_t kPresentPosH  = 57;
constexpr uint8_t kPresentSpeed = 58;
constexpr uint8_t kPresentLoad  = 60;
constexpr uint8_t kRealTemp     = 62;  // deg C
}  // namespace sram

constexpr uint8_t kTorqueOff = 0;
constexpr uint8_t kTorqueOn  = 1;

// 0..4095 steps = 0..360 deg (STS3235 datasheet; TODO: verify on STS3225/STS3215).
constexpr uint16_t kStepsPerRev  = 4096;
constexpr float kDegreesPerStep = 360.0f / static_cast<float>(kStepsPerRev);

}  // namespace reg

inline uint16_t DegreesToSteps(float degrees) {
  if (!std::isfinite(degrees)) {
    return 0;
  }
  float steps = degrees / reg::kDegreesPerStep;
  if (steps < 0.0f) {
    steps = 0.0f;
  }
  const float maxSteps = static_cast<float>(reg::kStepsPerRev - 1);
  if (steps > maxSteps) {
    steps = maxSteps;
  }
  return static_cast<uint16_t>(steps + 0.5f);
}

inline float StepsToDegrees(uint16_t steps) {
  return static_cast<float>(steps) * reg::kDegreesPerStep;
}

}  // namespace feetech
}  // namespace meister
