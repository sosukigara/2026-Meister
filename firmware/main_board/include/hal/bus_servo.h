#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>

#include "hal/servo.h"

namespace meister {
namespace hal {

struct StsTelemetry {
  uint16_t position_steps = 0;
  int16_t speed_raw = 0;     // bit15 sign (★要確認★ FT STS spec)
  int16_t load_raw = 0;      // bit10 sign, lower 10 bits 0..1000 (★要確認★ FT STS spec)
  uint8_t voltage_dv = 0;    // 0.1 V
  uint8_t temperature_c = 0;
  uint8_t status = 0;        // ErrorBit mask (register 65)
};

// Motion profile written to Goal Speed/Acceleration registers (★要確認★ on hardware).
struct BusMotionProfile {
  uint16_t speed_steps_per_sec;
  uint8_t accel;
};

constexpr BusMotionProfile kBusStartupProfile{500, 20};        // ~44 deg/s soft-start
constexpr BusMotionProfile kBusSteerOperatingProfile{2400, 60};  // ★要確認★
constexpr BusMotionProfile kBusArmOperatingProfile{1200, 30};    // ★要確認★
constexpr BusMotionProfile kBusGripperOperatingProfile{2000, 50};  // ★要確認★

// Half-duplex UART transport for FEETECH STS3235 serial bus servos (Serial1).
// Waveshare 25514 (Akizuki 131227) handles TX/RX direction automatically (dirPin = -1).
class StsBus {
 public:
  bool begin(uint32_t baud, int8_t rxPin, int8_t txPin, int8_t dirPin = -1,
             uint32_t interFrameGapUs = 200);

  bool isReady() const { return ready_; }

  bool writeTorqueEnable(uint8_t id, bool enable);
  bool writeTorqueEnableBroadcast(bool enable);
  bool writeMotionProfile(uint8_t id, uint16_t speedStepsPerSec, uint8_t accel);
  bool writeGoalPos(uint8_t id, uint16_t steps);
  bool syncWriteGoalPos(const uint8_t* ids, const uint16_t* steps, size_t count);
  bool readPresentPos(uint8_t id, uint16_t* outSteps, uint32_t timeoutUs = 3000,
                      bool ignoreBackoff = false);
  // Burst-read SRAM 56..65 (10 bytes): position, speed, load, voltage, temp, status.
  bool readServoTelemetry(uint8_t id, StsTelemetry* out, uint32_t timeoutUs = 3000);
  bool ping(uint8_t id, uint32_t timeoutUs = 3000);

  uint8_t lastServoError() const { return lastServoError_; }
  uint16_t consecutiveFailures() const { return consecutiveFailures_; }
  bool hasBusError() const { return lastServoError_ != 0 || consecutiveFailures_ >= 5; }
  uint8_t idFailures(uint8_t id) const;
  bool isIdBackedOff(uint8_t id) const;
  void clearBusError();

 private:
  static constexpr uint8_t kTrackedIds = 16;

  bool sendPacket(const uint8_t* data, size_t len);
  void recordFailure(uint8_t id);
  void recordSuccess(uint8_t id);

  bool ready_ = false;
  int8_t dirPin_ = -1;
  uint32_t interFrameGapUs_ = 200;
  uint8_t lastServoError_ = 0;
  uint16_t consecutiveFailures_ = 0;
  std::array<uint8_t, kTrackedIds> idFailures_{};
  std::array<uint32_t, kTrackedIds> idBackoffUntilMs_{};
};

// Function-local singleton avoids static initialization order dependency (R11).
StsBus& defaultStsBus();

class BusServoChannel : public IServoChannel {
 public:
  BusServoChannel(StsBus& bus, uint8_t id, int16_t rangeMinTenths,
                  int16_t rangeMaxTenths, int8_t direction = 1,
                  int16_t offsetSteps = 0,
                  BusMotionProfile operating_profile = kBusArmOperatingProfile);

  bool begin() override;
  bool ensureReady();
  bool isReady() const { return ready_; }
  bool setAngleTenths(int16_t tenths) override;
  void neutral() override;
  void setTorqueEnable(bool enable);
  bool holdPresentPosition(uint32_t timeoutUs = 3000);
  bool enableTorqueAtPresentPos(uint32_t timeoutUs = 3000);
  bool readTelemetryAndAngleTenths(StsTelemetry* outTelemetry, int16_t* outTenths,
                                   uint32_t timeoutUs = 3000) const;

  uint8_t id() const { return id_; }
  uint16_t angleToSteps(int16_t tenths) const;
  uint16_t neutralSteps() const;
  bool readAngleTenths(int16_t* outTenths, uint32_t timeoutUs = 3000) const;

 private:
  StsBus& bus_;
  uint8_t id_;
  int16_t rangeMinTenths_;
  int16_t rangeMaxTenths_;
  int8_t direction_;
  int16_t offsetSteps_;
  BusMotionProfile operating_profile_;
  bool ready_ = false;
  uint8_t begin_failures_ = 0;
  uint32_t next_retry_ms_ = 0;
  mutable int16_t lastReadTenths_ = -1;
};

}  // namespace hal
}  // namespace meister
