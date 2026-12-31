#ifdef ARDUINO

#include "imu_reporter.h"

#include <Arduino.h>

#include "hal/imu_bno055.h"
#include "hal/proto_uart.h"
#include "meister_config.h"
#include "meister_protocol.h"

namespace meister {
namespace {

constexpr uint32_t kRetryIntervalMs = 2000;  // ms

}  // namespace

void ImuReporter::begin() {
  if (!config::kImuEnabled) {
    ok_ = true;  // keep sensor error bit clear when IMU is disabled
    initializing_ = false;
    return;
  }
  const uint32_t now = millis();
  ok_ = false;
  lastRetryMs_ = now;
  hal::imu_bno055::startInit(config::kImuSdaPin, config::kImuSclPin,
                             config::kImuAddr, now);
  const auto status = hal::imu_bno055::pollInit(now);
  initializing_ = (status == hal::imu_bno055::InitStatus::kInProgress);
  ok_ = (status == hal::imu_bno055::InitStatus::kReady);
}

void ImuReporter::tick() {
  if (!config::kImuEnabled) {
    return;
  }
  const uint32_t now = millis();
  if (initializing_) {
    const auto status = hal::imu_bno055::pollInit(now);
    if (status == hal::imu_bno055::InitStatus::kInProgress) {
      return;
    }
    initializing_ = false;
    ok_ = (status == hal::imu_bno055::InitStatus::kReady);
    lastRetryMs_ = now;
    MSTE_LOG("[imu] bno055 %s (sda=%u scl=%u addr=0x%02X)\n", ok_ ? "ok" : "NG",
             config::kImuSdaPin, config::kImuSclPin, config::kImuAddr);
    return;
  }
  if (!ok_) {
    if (now - lastRetryMs_ >= kRetryIntervalMs) {
      begin();
    }
    return;
  }
  if (now - lastSendMs_ < config::kImuIntervalMs) {
    return;
  }
  lastSendMs_ = now;

  int16_t yaw = 0;
  int16_t roll = 0;
  int16_t pitch = 0;
  uint8_t calib = 0;
  if (!hal::imu_bno055::readEuler(&yaw, &roll, &pitch, &calib)) {
    ok_ = false;
    lastRetryMs_ = now;
    return;
  }

  uint8_t buf[proto::kMaxFrameSize];
  const size_t n = proto::EncodeImu(buf, sizeof(buf), txSeq_++, yaw, calib, roll, pitch);
  if (n == 0) {
    return;
  }
  const size_t written = hal::proto_uart::write(buf, n);
  if (written != n) {
    MSTE_LOG("[imu] short write %u/%u\n", static_cast<unsigned>(written),
             static_cast<unsigned>(n));
  }
}

bool ImuReporter::ok() const { return ok_; }

}  // namespace meister

#endif  // ARDUINO
