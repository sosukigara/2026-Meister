#ifdef ARDUINO

#include "hal/imu_bno055.h"

#include <Arduino.h>
#include <Wire.h>

namespace meister {
namespace hal {
namespace imu_bno055 {
namespace {

// TODO: verify register addresses and reset delays against Bosch BNO055 datasheet v1.4.
constexpr uint8_t kRegChipId = 0x00;
constexpr uint8_t kExpectedChipId = 0xA0;
constexpr uint8_t kRegEulerHeading = 0x1A;
constexpr uint8_t kRegCalibStat = 0x35;
constexpr uint8_t kRegOprMode = 0x3D;
constexpr uint8_t kOprModeConfig = 0x00;
constexpr uint8_t kOprModeNdof = 0x0C;
constexpr uint8_t kRegPwrMode = 0x3E;
constexpr uint8_t kPwrModeNormal = 0x00;
constexpr uint8_t kRegSysTrigger = 0x3F;
constexpr uint8_t kSysTriggerReset = 0x20;
constexpr uint8_t kRegPageId = 0x07;

constexpr uint16_t kMaxRawHeading = 5760;  // 360.0 deg * 16 LSB/deg
constexpr uint16_t kI2cTimeoutMs = 20;

enum class InitPhase : uint8_t {
  kIdle = 0,
  kWaitReset,
  kWaitConfig,
  kWaitPwr,
  kWaitNdof,
  kReady,
  kFailed,
};

uint8_t gAddr = 0;
InitPhase gPhase = InitPhase::kIdle;
uint32_t gPhaseStartMs = 0;
bool gWireStarted = false;

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(gAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

bool readRegs(uint8_t reg, uint8_t* buf, size_t n) {
  if (buf == nullptr || n == 0 || n > 255) {
    return false;
  }
  Wire.beginTransmission(gAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  const size_t got = Wire.requestFrom(gAddr, static_cast<uint8_t>(n));
  if (got != n) {
    while (Wire.available() > 0) {
      (void)Wire.read();
    }
    return false;
  }
  for (size_t i = 0; i < n; ++i) {
    buf[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

}  // namespace

void startInit(uint8_t sda, uint8_t scl, uint8_t addr, uint32_t nowMs) {
  gAddr = addr;
  gPhase = InitPhase::kFailed;
  if (gWireStarted) {
    Wire.end();
  }
  gWireStarted = Wire.begin(static_cast<int>(sda), static_cast<int>(scl));
  if (!gWireStarted) {
    return;
  }
  Wire.setTimeOut(kI2cTimeoutMs);
  if (!writeReg(kRegSysTrigger, kSysTriggerReset)) {
    return;
  }
  gPhase = InitPhase::kWaitReset;
  gPhaseStartMs = nowMs;
}

InitStatus pollInit(uint32_t nowMs) {
  switch (gPhase) {
    case InitPhase::kWaitReset:
      if (nowMs - gPhaseStartMs < 650) {
        return InitStatus::kInProgress;
      }
      if (!writeReg(kRegPageId, 0)) {
        gPhase = InitPhase::kFailed;
        return InitStatus::kFailed;
      }
      {
        uint8_t chip = 0;
        if (!readRegs(kRegChipId, &chip, 1) || chip != kExpectedChipId) {
          gPhase = InitPhase::kFailed;
          return InitStatus::kFailed;
        }
      }
      if (!writeReg(kRegOprMode, kOprModeConfig)) {
        gPhase = InitPhase::kFailed;
        return InitStatus::kFailed;
      }
      gPhase = InitPhase::kWaitConfig;
      gPhaseStartMs = nowMs;
      return InitStatus::kInProgress;

    case InitPhase::kWaitConfig:
      if (nowMs - gPhaseStartMs < 20) {
        return InitStatus::kInProgress;
      }
      if (!writeReg(kRegPwrMode, kPwrModeNormal)) {
        gPhase = InitPhase::kFailed;
        return InitStatus::kFailed;
      }
      gPhase = InitPhase::kWaitPwr;
      gPhaseStartMs = nowMs;
      return InitStatus::kInProgress;

    case InitPhase::kWaitPwr:
      if (nowMs - gPhaseStartMs < 10) {
        return InitStatus::kInProgress;
      }
      if (!writeReg(kRegOprMode, kOprModeNdof)) {
        gPhase = InitPhase::kFailed;
        return InitStatus::kFailed;
      }
      gPhase = InitPhase::kWaitNdof;
      gPhaseStartMs = nowMs;
      return InitStatus::kInProgress;

    case InitPhase::kWaitNdof:
      if (nowMs - gPhaseStartMs < 30) {
        return InitStatus::kInProgress;
      }
      gPhase = InitPhase::kReady;
      return InitStatus::kReady;

    case InitPhase::kReady:
      return InitStatus::kReady;

    case InitPhase::kIdle:
    case InitPhase::kFailed:
    default:
      return InitStatus::kFailed;
  }
}

bool ready() { return gPhase == InitPhase::kReady; }

bool readEuler(int16_t* yawTenths, int16_t* rollTenths, int16_t* pitchTenths, uint8_t* calib) {
  if (gPhase != InitPhase::kReady || yawTenths == nullptr || rollTenths == nullptr ||
      pitchTenths == nullptr || calib == nullptr) {
    return false;
  }
  uint8_t raw[6] = {};
  if (!readRegs(kRegEulerHeading, raw, sizeof(raw))) {
    gPhase = InitPhase::kFailed;
    return false;
  }
  const uint16_t heading = static_cast<uint16_t>(raw[0]) |
                           static_cast<uint16_t>(static_cast<uint16_t>(raw[1]) << 8);
  if (heading > kMaxRawHeading) {
    gPhase = InitPhase::kFailed;
    return false;
  }
  const int16_t rollRaw = static_cast<int16_t>(
      static_cast<uint16_t>(raw[2]) | static_cast<uint16_t>(static_cast<uint16_t>(raw[3]) << 8));
  const int16_t pitchRaw = static_cast<int16_t>(
      static_cast<uint16_t>(raw[4]) | static_cast<uint16_t>(static_cast<uint16_t>(raw[5]) << 8));

  uint8_t calibByte = 0;
  if (!readRegs(kRegCalibStat, &calibByte, 1)) {
    gPhase = InitPhase::kFailed;
    return false;
  }
  // BNO055 Euler heading increases clockwise (0..360 deg); ROS/REP-103 yaw is CCW (+left).
  // Convert LSB (1/16 deg) to 0.1 deg (10/16 = 5/8) with rounding, then negate modulo 3600.
  const uint16_t cwTenths =
      static_cast<uint16_t>((static_cast<uint32_t>(heading) * 5u + 4u) / 8u);
  *yawTenths = (cwTenths == 0u || cwTenths >= 3600u)
                   ? 0
                   : static_cast<int16_t>(3600u - cwTenths);
  const int32_t rollScaled = static_cast<int32_t>(rollRaw) * 5;
  const int32_t pitchScaled = static_cast<int32_t>(pitchRaw) * 5;
  *rollTenths = static_cast<int16_t>((rollScaled + (rollScaled >= 0 ? 4 : -4)) / 8);
  *pitchTenths = static_cast<int16_t>((pitchScaled + (pitchScaled >= 0 ? 4 : -4)) / 8);
  *calib = calibByte;
  return true;
}

bool readYaw(int16_t* yawTenths, uint8_t* calib) {
  int16_t roll = 0;
  int16_t pitch = 0;
  return readEuler(yawTenths, &roll, &pitch, calib);
}

}  // namespace imu_bno055
}  // namespace hal
}  // namespace meister

#endif  // ARDUINO
