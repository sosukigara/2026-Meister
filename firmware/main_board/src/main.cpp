#ifdef ARDUINO

#include <Arduino.h>
#ifdef ESP32
#include <esp_system.h>
#include <esp_task_wdt.h>
#endif

#include "command_dispatch.h"
#include "feedback.h"
#include "hal/proto_uart.h"
#include "imu_reporter.h"
#include "meister_config.h"
#include "meister_protocol.h"

namespace {

meister::CommandDispatch gDispatch;
meister::Feedback gFeedback;
meister::ImuReporter gImu;
#ifdef ESP32
bool gWdtSubscribed = false;
#endif

}  // namespace

void setup() {
  meister::hal::proto_uart::begin(meister::config::kProtoBaudActive,
                                  meister::config::kProtoRxPinActive,
                                  meister::config::kProtoTxPinActive,
                                  meister::config::kProtoUseUsb0);
  const bool servoOk = gDispatch.begin();
  gImu.begin();

#ifdef ESP32
  MSTE_LOG("[meister-esp] reset_reason=%d\n", static_cast<int>(esp_reset_reason()));
  const esp_err_t wdtErr = esp_task_wdt_add(nullptr);
  gWdtSubscribed = (wdtErr == ESP_OK || wdtErr == ESP_ERR_INVALID_ARG);
#endif

  MSTE_LOG("[meister-esp] boot OK (servos=%s)\n", servoOk ? "ok" : "FAIL");
  MSTE_LOG("[meister-esp] uart=%s baud=%lu\n", meister::config::kProtoPortName,
           static_cast<unsigned long>(meister::config::kProtoBaudActive));
}

void loop() {
#ifdef ESP32
  if (gWdtSubscribed) {
    esp_task_wdt_reset();
  }
#endif
  const uint32_t now = millis();
  constexpr size_t kMaxRxBytesPerLoop = 64;
  size_t rxCount = 0;
  while (rxCount < kMaxRxBytesPerLoop && meister::hal::proto_uart::available() > 0) {
    const int b = meister::hal::proto_uart::read();
    if (b < 0) {
      break;
    }
    gDispatch.feedRxByte(static_cast<uint8_t>(b), now);
    ++rxCount;
  }
  gDispatch.tick(now);
  gImu.tick();
  const uint8_t errors = static_cast<uint8_t>(
      gDispatch.errorFlags() | (gImu.ok() ? 0 : meister::proto::kFbErrorSensor));
  meister::FeedbackTelemetry telemetry;
  telemetry.stateFlags = gDispatch.stateFlags();
  telemetry.estopReason = gDispatch.estopActive() ? gDispatch.estopReason() : 0;
  telemetry.lastRxSeq = gDispatch.lastRxSeq();
  telemetry.rxCrcErr = gDispatch.rxCrcErr();
  telemetry.busErrCnt = gDispatch.busErrCnt();
  telemetry.uptimeMs = now;
  gFeedback.tick(errors, &gDispatch.arm(), telemetry);
}

#endif  // ARDUINO
