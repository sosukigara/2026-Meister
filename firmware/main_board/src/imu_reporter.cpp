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
    return;
  }
  ok_ = hal::imu_bno055::begin(config::kImuSdaPin, config::kImuSclPin,
                               config::kImuAddr);
  MSTE_LOG("[imu] bno055 %s (sda=%u scl=%u addr=0x%02X)\n", ok_ ? "ok" : "NG",
           config::kImuSdaPin, config::kImuSclPin, config::kImuAddr);
}

void ImuReporter::tick() {
  if (!config::kImuEnabled) {
    return;
  }
  const uint32_t now = millis();
  if (!ok_) {
    if (now - lastRetryMs_ >= kRetryIntervalMs) {
      lastRetryMs_ = now;
      begin();
    }
    return;
  }
  if (now - lastSendMs_ < config::kImuIntervalMs) {
    return;
  }
  lastSendMs_ = now;

  int16_t yaw = 0;
  uint8_t calib = 0;
  if (!hal::imu_bno055::readYaw(&yaw, &calib)) {
    ok_ = false;
    return;
  }

  uint8_t buf[proto::kMaxFrameSize];
  const size_t n = proto::EncodeImu(buf, sizeof(buf), yaw, calib);
  hal::proto_uart::write(buf, n);
}

bool ImuReporter::ok() const { return ok_; }

}  // namespace meister

#endif  // ARDUINO
