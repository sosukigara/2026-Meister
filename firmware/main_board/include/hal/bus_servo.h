#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hal/servo.h"

namespace meister {
namespace hal {

// Half-duplex UART transport for FEETECH STS3235 serial bus servos (Serial1).
// Waveshare 25514 (Akizuki 131227) handles TX/RX direction automatically (dirPin = -1).
class StsBus {
 public:
  bool begin(uint32_t baud, int8_t rxPin, int8_t txPin, int8_t dirPin = -1,
             uint32_t interFrameGapUs = 200);

  bool isReady() const { return ready_; }

  bool writeTorqueEnable(uint8_t id, bool enable);
  bool writeGoalPos(uint8_t id, uint16_t steps);
  bool syncWriteGoalPos(const uint8_t* ids, const uint16_t* steps, size_t count);
  bool readPresentPos(uint8_t id, uint16_t* outSteps, uint32_t timeoutUs = 3000);
  bool ping(uint8_t id, uint32_t timeoutUs = 3000);

 private:
  bool sendPacket(const uint8_t* data, size_t len);

  bool ready_ = false;
  int8_t dirPin_ = -1;
  uint32_t interFrameGapUs_ = 200;
};

// Function-local singleton avoids static initialization order dependency (R11).
StsBus& defaultStsBus();

class BusServoChannel : public IServoChannel {
 public:
  BusServoChannel(StsBus& bus, uint8_t id, int16_t rangeMinTenths,
                  int16_t rangeMaxTenths, int8_t direction = 1,
                  int16_t offsetSteps = 0);

  bool begin() override;
  bool setAngleTenths(int16_t tenths) override;
  void neutral() override;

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
  bool ready_ = false;
};

}  // namespace hal
}  // namespace meister
