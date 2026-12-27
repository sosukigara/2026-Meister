#include <Arduino.h>
#include <Wire.h>

namespace {

constexpr uint8_t kSdaPin = 8;
constexpr uint8_t kSclPin = 9;
constexpr uint8_t kImuAddr = 0x28;
constexpr uint8_t kRegChipId = 0x00;
constexpr uint8_t kExpectedChipId = 0xA0;
constexpr uint8_t kRegEulerHeadingL = 0x1A;
constexpr uint8_t kRegCalibStat = 0x35;
constexpr uint8_t kRegOprMode = 0x3D;
constexpr uint8_t kRegPwrMode = 0x3E;
constexpr uint8_t kRegSysTrigger = 0x3F;
constexpr uint8_t kRegPageId = 0x07;

constexpr uint8_t kOprModeConfig = 0x00;
constexpr uint8_t kOprModeNdof = 0x0C;
constexpr uint8_t kPwrModeNormal = 0x00;
constexpr uint8_t kSysTriggerReset = 0x20;

constexpr uint32_t kSampleIntervalMs = 20;   // 50 Hz
constexpr uint32_t kInitRetryMs = 2000;
constexpr uint32_t kErrorIntervalMs = 1000;
constexpr uint8_t kMaxReadFailures = 5;
constexpr uint16_t kI2cTimeoutMs = 20;

bool gReady = false;
bool gWireBegun = false;
uint32_t gNextInitMs = 0;
uint32_t gLastErrorMs = 0;
uint32_t gNextSampleMs = 0;
uint8_t gReadFailures = 0;
uint8_t gLastChipId = 0;
uint8_t gLastMode = 0;

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(kImuAddr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission(true) == 0;
}

bool readRegs(uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(kImuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  const size_t got = Wire.requestFrom(kImuAddr, len);
  if (got != len) {
    while (Wire.available() > 0) {
      (void)Wire.read();
    }
    return false;
  }

  for (uint8_t i = 0; i < len; ++i) {
    buf[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

bool initBno055() {
  gLastChipId = 0;
  gLastMode = 0;

  if (gWireBegun) {
    Wire.end();
    gWireBegun = false;
  }
  gWireBegun = Wire.begin(static_cast<int>(kSdaPin), static_cast<int>(kSclPin));
  if (!gWireBegun) {
    return false;
  }
  Wire.setTimeOut(kI2cTimeoutMs);

  // Reset, then wait for the BNO055 to come back.
  if (!writeReg(kRegSysTrigger, kSysTriggerReset)) {
    return false;
  }
  delay(700);

  if (!writeReg(kRegPageId, 0)) {
    return false;
  }

  uint8_t chip = 0;
  if (!readRegs(kRegChipId, &chip, 1)) {
    return false;
  }
  gLastChipId = chip;
  if (chip != kExpectedChipId) {
    return false;
  }

  // CONFIG -> NORMAL power -> NDOF, then read back the mode register.
  if (!writeReg(kRegOprMode, kOprModeConfig)) {
    return false;
  }
  delay(25);
  if (!writeReg(kRegPwrMode, kPwrModeNormal)) {
    return false;
  }
  delay(15);
  if (!writeReg(kRegOprMode, kOprModeNdof)) {
    return false;
  }
  delay(50);
  if (!readRegs(kRegOprMode, &gLastMode, 1)) {
    return false;
  }
  return true;
}

bool readSample(float* heading, float* roll, float* pitch, uint8_t* calib) {
  uint8_t euler[6] = {};
  if (!readRegs(kRegEulerHeadingL, euler, sizeof(euler))) {
    return false;
  }

  uint8_t calibRaw = 0;
  if (!readRegs(kRegCalibStat, &calibRaw, 1)) {
    return false;
  }

  const uint16_t headingRaw = static_cast<uint16_t>(euler[0]) |
                              (static_cast<uint16_t>(euler[1]) << 8);
  const int16_t rollRaw = static_cast<int16_t>(
      static_cast<uint16_t>(euler[2]) | (static_cast<uint16_t>(euler[3]) << 8));
  const int16_t pitchRaw = static_cast<int16_t>(
      static_cast<uint16_t>(euler[4]) | (static_cast<uint16_t>(euler[5]) << 8));

  *heading = static_cast<float>(headingRaw) / 16.0f;
  *roll = static_cast<float>(rollRaw) / 16.0f;
  *pitch = static_cast<float>(pitchRaw) / 16.0f;
  *calib = calibRaw;
  return true;
}

void emitInitError() {
  Serial.printf("{\"type\":\"error\",\"stage\":\"init\",\"chip\":%u,\"ok\":false}\n",
                static_cast<unsigned>(gLastChipId));
}

}  // namespace

void setup() {
  Serial.begin(115200);
  gNextInitMs = millis();
}

void loop() {
  const uint32_t now = millis();

  if (!gReady) {
    if (static_cast<int32_t>(now - gNextInitMs) >= 0) {
      gNextInitMs = now + kInitRetryMs;
      if (initBno055()) {
        gReady = true;
        gReadFailures = 0;
        gNextSampleMs = millis() + kSampleIntervalMs;
        Serial.printf("{\"type\":\"boot\",\"chip\":%u,\"mode\":%u}\n",
                      static_cast<unsigned>(gLastChipId),
                      static_cast<unsigned>(gLastMode));
      } else {
        gLastErrorMs = millis();
        emitInitError();
      }
    } else if (static_cast<int32_t>(now - gLastErrorMs) >=
               static_cast<int32_t>(kErrorIntervalMs)) {
      gLastErrorMs = now;
      emitInitError();
    }
    return;
  }

  if (static_cast<int32_t>(now - gNextSampleMs) < 0) {
    return;
  }
  gNextSampleMs += kSampleIntervalMs;
  if (static_cast<int32_t>(now - gNextSampleMs) >= 0) {
    gNextSampleMs = now + kSampleIntervalMs;
  }

  float yaw = 0.0f;
  float roll = 0.0f;
  float pitch = 0.0f;
  uint8_t calib = 0;

  if (readSample(&yaw, &roll, &pitch, &calib)) {
    gReadFailures = 0;
    const unsigned sys = (calib >> 6) & 0x03u;
    const unsigned gyro = (calib >> 4) & 0x03u;
    const unsigned acc = (calib >> 2) & 0x03u;
    const unsigned mag = calib & 0x03u;
    Serial.printf(
        "{\"type\":\"imu\",\"yaw\":%.2f,\"roll\":%.2f,\"pitch\":%.2f,"
        "\"calib\":{\"sys\":%u,\"gyro\":%u,\"acc\":%u,\"mag\":%u},\"ok\":true}\n",
        yaw, roll, pitch, sys, gyro, acc, mag);
    return;
  }

  if (++gReadFailures >= kMaxReadFailures) {
    gReadFailures = 0;
    gReady = false;
    gNextInitMs = millis();
    gLastErrorMs = millis();
  }
}
