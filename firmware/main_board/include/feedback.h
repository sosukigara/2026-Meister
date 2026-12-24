#pragma once

#include <stdint.h>

namespace meister {

class Arm;

struct FeedbackTelemetry {
  uint8_t stateFlags = 0;
  uint8_t estopReason = 0;
  uint8_t lastRxSeq = 0;
  uint16_t rxCrcErr = 0;
  uint16_t busErrCnt = 0;
  uint32_t uptimeMs = 0;
};

class Feedback {
 public:
  void tick(uint8_t errorFlags, Arm* arm,
            const FeedbackTelemetry& telemetry = FeedbackTelemetry{});

 private:
  void pollBusTelemetry();
  void sendHealth(uint8_t id, uint16_t posSteps, int16_t speedRaw, int16_t loadRaw,
                  uint8_t voltDv, uint8_t tempC, uint8_t status);

  static constexpr uint8_t kMaxHealthId = 8;

  uint32_t lastSendMs_ = 0;
  uint8_t txSeq_ = 0;
  uint8_t nextHealthPollIdx_ = 0;
  uint8_t steerFrameDiv_ = 0;
  int16_t healthTenths_[kMaxHealthId + 1] = {
      -10000, -10000, -10000, -10000, -10000, -10000, -10000, -10000, -10000};
  uint32_t lastHealthMs_[kMaxHealthId + 1] = {};
  bool hasHealth_[kMaxHealthId + 1] = {};
};

}  // namespace meister
