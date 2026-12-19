#ifdef ARDUINO

#include <Arduino.h>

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

}  // namespace

void setup() {
  meister::hal::proto_uart::begin(meister::config::kProtoBaudActive,
                                  meister::config::kProtoRxPinActive,
                                  meister::config::kProtoTxPinActive,
                                  meister::config::kProtoUseUsb0);
  const bool servoOk = gDispatch.begin();
  gImu.begin();

  MSTE_LOG("[meister-esp] boot OK (servos=%s)\n", servoOk ? "ok" : "FAIL");
  MSTE_LOG("[meister-esp] uart=%s baud=%lu\n", meister::config::kProtoPortName,
           static_cast<unsigned long>(meister::config::kProtoBaudActive));
}

void loop() {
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
  gFeedback.tick(errors, &gDispatch.arm());
}

#endif  // ARDUINO
