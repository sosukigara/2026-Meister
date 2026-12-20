#pragma once

#include <stdint.h>

namespace meister_imu {
namespace config {

constexpr uint32_t kTxIntervalMs = 20;      // 50 Hz (matches ROS 2 odometry rate)
constexpr uint32_t kDrawIntervalMs = 33;    // 30 Hz UI refresh
constexpr uint32_t kSerialBaud = 115200;
constexpr uint32_t kImuFreshTimeoutMs = 1000;

// Fixed-point protocol scales (M5Unified imu_data_t uses G and deg/s).
constexpr float kAccelScale = 1000.0f;  // 1 G = 1000 counts (milli-G)
constexpr float kGyroScale = 100.0f;    // 1 deg/s = 100 counts (centi-deg/s)

constexpr float kRadToDeg = 57.29577951308232f;
constexpr float kDegToRad = 0.017453292519943295f;

// Yaw integration & ZUPT parameters.
constexpr float kYawMaxDtS = 1.0f;
constexpr float kYawMinCosPitch = 0.2f;
constexpr uint32_t kYawCalibrationMs = 1500;
constexpr float kYawBiasAdaptRate = 0.005f;
constexpr float kYawStillGyroThreshold = 0.55f;  // deg/s (bias-corrected; avoids eating slow turns)
constexpr uint32_t kYawStillHoldUs = 250000u;    // require 250 ms continuous stillness before ZUPT bias adapt
constexpr float kYawCalibStillGyroMax = 3.0f;    // deg/s raw motion reject during startup bias calibration
constexpr float kYawGyroLowpassAlpha = 0.35f;
constexpr float kYawAccelLowpassAlpha = 0.15f;
constexpr float kYawAccelValidTolerance = 0.15f;  // |accel| deviation from 1 G
constexpr float kTiltComplementaryAlpha = 0.96f;

}  // namespace config
}  // namespace meister_imu
