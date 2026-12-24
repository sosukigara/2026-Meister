#include <M5Unified.h>

#include <atomic>
#include <cmath>
#include <inttypes.h>
#include <stddef.h>

#include "imu_config.h"
#include "imu_protocol.h"
#include "imu_sampling.h"
#include "imu_view.h"
#include "imu_yaw.h"

namespace {

meister_imu::ImuView g_view;
meister_imu::YawTracker g_yaw;
meister_imu::RawImu g_latest;
meister_imu::protocol::Sample g_tx_sample;
meister_imu::RawImu g_tx_raw;
portMUX_TYPE g_sample_mux = portMUX_INITIALIZER_UNLOCKED;
std::atomic<bool> g_sample_dirty{true};

constexpr uint32_t kImuRecoveryIntervalMs = 2000;

bool g_yaw_calibrated = false;
bool g_cal_started = false;
uint32_t g_cal_start_ms = 0;
bool g_has_imu_sample = false;
bool g_prev_fresh = false;
bool g_imu_lost = false;
uint32_t g_last_fresh_ms = 0;
uint32_t g_last_recovery_ms = 0;
uint32_t g_last_draw_ms = 0;
uint32_t g_window_start_ms = 0;
uint32_t g_frames_in_window = 0;
std::atomic<uint32_t> g_tx_hz{0};
std::atomic<bool> g_tx_ok{false};

uint16_t YawDegToCentiDeg(float yaw_deg) {
  if (!std::isfinite(yaw_deg)) {
    return 0;
  }
  float wrapped = std::fmod(yaw_deg, 360.0f);
  if (wrapped < 0.0f) {
    wrapped += 360.0f;
  }
  int32_t cdeg = static_cast<int32_t>(std::lround(wrapped * 100.0f));
  cdeg = ((cdeg % 36000) + 36000) % 36000;
  return static_cast<uint16_t>(cdeg);
}

const char* ImuTypeName(m5::imu_t type) {
  switch (type) {
    case m5::imu_bmi270: return "BMI270";
    case m5::imu_mpu6886: return "MPU6886";
    case m5::imu_mpu6050: return "MPU6050";
    case m5::imu_mpu9250: return "MPU9250";
    case m5::imu_sh200q: return "SH200Q";
    case m5::imu_unknown: return "unknown";
    case m5::imu_none: return "none";
    default: return "?";
  }
}

// Dedicated TX task keeps 50 Hz serial output decoupled from UI draw latency.
void TxTask(void*) {
  TickType_t wake = xTaskGetTickCount();
  g_window_start_ms = millis();
  g_frames_in_window = 0;
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(meister_imu::config::kTxIntervalMs));

    if (!static_cast<bool>(Serial)) {
      // USB-CDC host not connected: do not block on Serial.write or count phantom TX Hz.
      g_tx_ok.store(false, std::memory_order_relaxed);
      continue;
    }

    meister_imu::protocol::Sample sample;
    portENTER_CRITICAL(&g_sample_mux);
    sample = g_tx_sample;
    portEXIT_CRITICAL(&g_sample_mux);

    uint8_t frame[meister_imu::protocol::kFrameSize];
    const size_t n = meister_imu::protocol::EncodeFrame(frame, sizeof(frame), sample);
    const bool ok = (n == meister_imu::protocol::kFrameSize) &&
                    (Serial.availableForWrite() >= static_cast<int>(n)) &&
                    (Serial.write(frame, n) == n);
    g_tx_ok.store(ok, std::memory_order_relaxed);

    ++g_frames_in_window;
    const uint32_t now = millis();
    const uint32_t elapsed = now - g_window_start_ms;
    if (elapsed >= 1000) {
      const uint32_t hz = static_cast<uint32_t>(
          (static_cast<uint64_t>(g_frames_in_window) * 1000u) / elapsed);
      g_tx_hz.store(hz, std::memory_order_relaxed);
      g_window_start_ms = now;
      g_frames_in_window = 0;
    }
  }
}

// Dedicated IMU acquisition task: sampling, gyro bias calibration, yaw integration and
// serial-link recovery no longer block on (or get blocked by) UI drawing / touch.
void ImuTask(void*) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    const uint32_t now = millis();
    bool imu_updated = false;
    if (M5.Imu.update() != 0) {
      const m5::imu_data_t data = M5.Imu.getImuData();
      g_latest.accel[0] = data.accel.x;
      g_latest.accel[1] = data.accel.y;
      g_latest.accel[2] = data.accel.z;
      g_latest.gyro[0] = data.gyro.x;
      g_latest.gyro[1] = data.gyro.y;
      g_latest.gyro[2] = data.gyro.z;
      g_latest.timestamp_ms = now;
      g_latest.timestamp_us = data.usec;
      g_latest.present = true;
      g_has_imu_sample = true;
      g_last_fresh_ms = now;
      imu_updated = true;

      if (g_imu_lost) {
        g_yaw.Reset();
        g_yaw.ResetBiasAccum();
        g_yaw_calibrated = false;
        g_cal_started = false;
        g_imu_lost = false;
      }

      if (!g_yaw_calibrated) {
        const float a_mag = std::hypot(g_latest.accel[0],
                                       std::hypot(g_latest.accel[1], g_latest.accel[2]));
        const bool cal_still =
            std::fabs(a_mag - 1.0f) <= meister_imu::config::kYawAccelValidTolerance &&
            std::fabs(g_latest.gyro[0]) <= meister_imu::config::kYawCalibStillGyroMax &&
            std::fabs(g_latest.gyro[1]) <= meister_imu::config::kYawCalibStillGyroMax &&
            std::fabs(g_latest.gyro[2]) <= meister_imu::config::kYawCalibStillGyroMax;
        if (!cal_still) {
          g_cal_started = false;
          g_yaw.ResetBiasAccum();
        } else {
          if (!g_cal_started) {
            g_cal_start_ms = now;
            g_cal_started = true;
          }
          g_yaw.BiasSample(g_latest.gyro);
          if (now - g_cal_start_ms >= meister_imu::config::kYawCalibrationMs) {
            g_yaw.FinishBias();
            g_yaw.Reset();
            g_yaw_calibrated = true;
          }
        }
      } else {
        g_yaw.Update(g_latest);
      }
    }

    const bool is_fresh =
        g_has_imu_sample &&
        (now - g_last_fresh_ms) <= meister_imu::config::kImuFreshTimeoutMs;
    if (!is_fresh) {
      g_has_imu_sample = false;
      g_imu_lost = true;
      if (now - g_last_recovery_ms >= kImuRecoveryIntervalMs) {
        g_last_recovery_ms = now;
        M5.In_I2C.release();
        M5.In_I2C.begin();
        if (M5.Imu.begin(&M5.In_I2C)) {
          M5.Imu.setCalibration(0, 0, 0);  // YawTracker handles static gyro bias removal without conflicting drift
        }
      }
    }
    const bool freshness_changed = (is_fresh != g_prev_fresh);

    if (imu_updated || freshness_changed) {
      g_prev_fresh = is_fresh;
      meister_imu::RawImu raw = g_latest;
      // Gate healthy status until static gyro bias calibration completes so downstream bridges
      // do not consume uncalibrated gyro bias and frozen zero yaw marked valid.
      raw.present = is_fresh && g_yaw_calibrated;
      if (!is_fresh) {
        raw.timestamp_ms = now;
      }
      if (is_fresh && g_yaw_calibrated) {
        for (int i = 0; i < 3; ++i) {
          raw.gyro[i] -= g_yaw.bias(i);
        }
      }

      meister_imu::protocol::Sample sample;
      meister_imu::ConvertSample(raw, &sample);
      sample.yaw_centideg = raw.present ? YawDegToCentiDeg(g_yaw.yaw_deg()) : 0;

      portENTER_CRITICAL(&g_sample_mux);
      g_tx_sample = sample;
      g_tx_raw = raw;
      portEXIT_CRITICAL(&g_sample_mux);
      g_sample_dirty.store(true, std::memory_order_release);
    }
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(2));
  }
}

}  // namespace

void setup() {
  auto cfg = M5.config();
  cfg.internal_imu = true;
  cfg.external_imu = false;
  M5.begin(cfg);

  M5.Imu.setCalibration(0, 0, 0);  // YawTracker handles static gyro bias removal without conflicting drift
  Serial.begin(meister_imu::config::kSerialBaud);
  g_last_recovery_ms = millis();
  g_tx_sample.status = meister_imu::protocol::kImuMissing;

  Serial.printf(
      "M5Stack_IMU ready: imu=%s frame=%zu bytes interval=%" PRIu32 " ms display=%" PRId32 "x%" PRId32 " "
      "yaw_cal=%" PRIu32 " ms\n",
      ImuTypeName(M5.Imu.getType()), meister_imu::protocol::kFrameSize,
      meister_imu::config::kTxIntervalMs, static_cast<int32_t>(M5.Display.width()),
      static_cast<int32_t>(M5.Display.height()), meister_imu::config::kYawCalibrationMs);
  g_view.Begin();

  if (xTaskCreatePinnedToCore(TxTask, "imu_tx", 4096, nullptr, 2, nullptr, 0) != pdPASS) {
    Serial.println("M5Stack_IMU ERROR: failed to create imu_tx task");
  }
  if (xTaskCreatePinnedToCore(ImuTask, "imu_sample", 4096, nullptr, 3, nullptr, 1) != pdPASS) {
    Serial.println("M5Stack_IMU ERROR: failed to create imu_sample task");
  }
}

void loop() {
  const uint32_t now = millis();
  const bool need_draw = (now - g_last_draw_ms) >= meister_imu::config::kDrawIntervalMs;
  if (g_sample_dirty.exchange(false, std::memory_order_acq_rel) || need_draw) {
    meister_imu::protocol::Sample sample;
    meister_imu::RawImu raw;
    portENTER_CRITICAL(&g_sample_mux);
    sample = g_tx_sample;
    raw = g_tx_raw;
    portEXIT_CRITICAL(&g_sample_mux);
    g_view.Draw(sample, raw, g_tx_hz.load(std::memory_order_relaxed),
                g_tx_ok.load(std::memory_order_relaxed));
    g_last_draw_ms = now;
  }

  M5.update();
  // Accidental screen touches no longer reset yaw; yaw adaptation is IMU-task owned.
  delay(5);
}
