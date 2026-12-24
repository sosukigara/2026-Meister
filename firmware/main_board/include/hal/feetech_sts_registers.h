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

// STS3235 12V uses little-endian 16-bit registers (STS/SMS series memory map).
enum class Endianness : uint8_t {
  kLittle = 0,
  kBig    = 1,
};
constexpr Endianness kEndianness = Endianness::kLittle;

// FEETECH STS3235 12V register map, verified against the official FEETECH STS memory table:
// https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-sts/
namespace reg {

constexpr bool kRegisterMapVerified = true;

constexpr uint8_t kAddrUnknown = 0xFF;

namespace eprom {
constexpr uint8_t kServoId      = 5;
constexpr uint8_t kBaud         = 6;   // 0..7 -> 1M/500k/250k/128k/115200/76800/57600/38400
constexpr uint8_t kResponseLevel = 8;  // 0=reply to READ/PING only, 1=reply to all instructions
constexpr uint8_t kMaxTempLimit = 13;  // deg C
constexpr uint8_t kMaxVoltLimit = 14;  // 0.1 V
constexpr uint8_t kMinVoltLimit = 15;  // 0.1 V
constexpr uint8_t kPhase        = 18;
constexpr uint8_t kOvercurrentTime = 38;  // 10 ms units
constexpr uint8_t kTorqueEnable = 40;  // 0=off, 1=on, 128=midpoint calibrate
constexpr uint8_t kAcceleration = 41;
constexpr uint8_t kGoalPosL     = 42;
constexpr uint8_t kGoalPosH     = 43;
constexpr uint8_t kPwmSpeedL    = 44;  // 2B LE PWM open-loop speed
constexpr uint8_t kGoalSpeed    = 46;  // 2B LE running speed
constexpr uint8_t kTorqueLimitL = 48;  // 2B LE
constexpr uint8_t kReturnDelay  = kAddrUnknown;  // unverified; do not use
}  // namespace eprom

namespace sram {
constexpr uint8_t kLockFlag     = 55;
constexpr uint8_t kPresentPosL  = 56;
constexpr uint8_t kPresentPosH  = 57;
constexpr uint8_t kPresentSpeed = 58;
constexpr uint8_t kPresentLoad  = 60;
constexpr uint8_t kPresentVolt  = 62;  // 0.1 V
constexpr uint8_t kRealTemp     = 63;  // deg C
constexpr uint8_t kServoStatus  = 65;  // 0x41 fault/status flags
constexpr uint8_t kPresentCurrent = 69;  // 0x45 2B LE (6.5 mA/step)
}  // namespace sram

constexpr uint8_t kTorqueOff = 0;
constexpr uint8_t kTorqueOn  = 1;

// 0..4095 steps = 0..360 deg, center 180 deg = 2048 (STS3235 datasheet).
constexpr uint16_t kStepsPerRev  = 4096;
constexpr uint16_t kCenterStep   = 2048;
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

// FEETECH STS Present Position (56..57): bit15 = direction/sign, bits 0..14 = magnitude steps.
// The sign bit must not be masked off; positive single-turn positions are returned unchanged,
// negative (multi-turn) reports wrap into the 4096-step circle.
inline int32_t PresentPositionSignedSteps(uint16_t raw) {
  const int32_t magnitude = static_cast<int32_t>(raw & 0x7FFFu);
  return ((raw & 0x8000u) != 0) ? -magnitude : magnitude;
}

inline uint16_t PresentPositionToSteps(uint16_t raw) {
  int32_t wrapped = PresentPositionSignedSteps(raw) % static_cast<int32_t>(reg::kStepsPerRev);
  if (wrapped < 0) {
    wrapped += static_cast<int32_t>(reg::kStepsPerRev);
  }
  return static_cast<uint16_t>(wrapped);
}

// Map command in tenths of degree within [rangeMinTenths, rangeMaxTenths] onto STS3235 steps
// centered at 180 deg (step 2048) so the travel stays away from the 0/4095 wrap boundary.
inline uint16_t TenthsToCenteredSteps(int16_t tenths, int16_t rangeMinTenths,
                                      int16_t rangeMaxTenths, int8_t direction = 1,
                                      int16_t offsetSteps = 0) {
  if (rangeMaxTenths <= rangeMinTenths) {
    return reg::kCenterStep;
  }
  if (tenths < rangeMinTenths) {
    tenths = rangeMinTenths;
  }
  if (tenths > rangeMaxTenths) {
    tenths = rangeMaxTenths;
  }
  const float midTenths =
      0.5f * (static_cast<float>(rangeMinTenths) + static_cast<float>(rangeMaxTenths));
  const float deltaDeg = (static_cast<float>(tenths) - midTenths) * 0.1f;
  const float sign = (direction < 0) ? -1.0f : 1.0f;
  const int32_t raw =
      static_cast<int32_t>(DegreesToSteps(180.0f + sign * deltaDeg)) + offsetSteps;
  if (raw < 0) {
    return 0;
  }
  if (raw >= static_cast<int32_t>(reg::kStepsPerRev)) {
    return static_cast<uint16_t>(reg::kStepsPerRev - 1);
  }
  return static_cast<uint16_t>(raw);
}

// Inverse of TenthsToCenteredSteps: convert raw STS3235 steps (0..4095) back to tenths of degree
// within [rangeMinTenths, rangeMaxTenths].
inline int16_t CenteredStepsToTenths(uint16_t steps, int16_t rangeMinTenths,
                                     int16_t rangeMaxTenths, int8_t direction = 1,
                                     int16_t offsetSteps = 0) {
  if (rangeMaxTenths <= rangeMinTenths) {
    return rangeMinTenths;
  }
  const int32_t unoffset = static_cast<int32_t>(steps) - static_cast<int32_t>(offsetSteps);
  const float deg = static_cast<float>(unoffset) * reg::kDegreesPerStep;
  const float sign = (direction < 0) ? -1.0f : 1.0f;
  const float deltaDeg = sign * (deg - 180.0f);
  const float midTenths =
      0.5f * (static_cast<float>(rangeMinTenths) + static_cast<float>(rangeMaxTenths));
  const float rawTenths = midTenths + deltaDeg * 10.0f;
  const int32_t rounded = static_cast<int32_t>(std::lround(rawTenths));
  if (rounded < rangeMinTenths) {
    return rangeMinTenths;
  }
  if (rounded > rangeMaxTenths) {
    return rangeMaxTenths;
  }
  return static_cast<int16_t>(rounded);
}

// Wrap-safe variant for full 0..3600 ranges: prevents a 1-step overshoot across the 0/4095
// encoder boundary from jumping 0 <-> 3600 by keeping the candidate closest to prevTenths.
inline int16_t CenteredStepsToTenthsUnwrapped(uint16_t steps, int16_t prevTenths,
                                              int16_t rangeMinTenths,
                                              int16_t rangeMaxTenths,
                                              int8_t direction = 1,
                                              int16_t offsetSteps = 0) {
  const int16_t cur = CenteredStepsToTenths(steps, rangeMinTenths, rangeMaxTenths,
                                            direction, offsetSteps);
  if (prevTenths < rangeMinTenths || prevTenths > rangeMaxTenths) {
    return cur;
  }
  const int32_t span = static_cast<int32_t>(rangeMaxTenths) - rangeMinTenths;
  if (span < 3500) {
    return cur;
  }
  const int32_t diff = static_cast<int32_t>(cur) - static_cast<int32_t>(prevTenths);
  constexpr int32_t kBoundaryMarginTenths = 200;
  const bool prevNearMin = (prevTenths - rangeMinTenths) < kBoundaryMarginTenths;
  const bool prevNearMax = (rangeMaxTenths - prevTenths) < kBoundaryMarginTenths;
  const bool curNearMin = (cur - rangeMinTenths) < kBoundaryMarginTenths;
  const bool curNearMax = (rangeMaxTenths - cur) < kBoundaryMarginTenths;
  if (diff > 1800 && prevNearMin && curNearMax &&
      prevTenths > rangeMinTenths) {
    return rangeMinTenths;
  }
  if (diff < -1800 && prevNearMax && curNearMin &&
      prevTenths < rangeMaxTenths) {
    return rangeMaxTenths;
  }
  return cur;
}

}  // namespace feetech
}  // namespace meister
