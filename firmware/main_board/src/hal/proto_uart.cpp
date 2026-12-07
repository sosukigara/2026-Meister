#ifdef ARDUINO

#include "hal/proto_uart.h"

#include <Arduino.h>

namespace meister {
namespace hal {
namespace proto_uart {
namespace {

bool gUseUsb0 = false;

HardwareSerial& port() {
  return gUseUsb0 ? Serial : Serial2;
}

}  // namespace

void begin(uint32_t baud, int8_t rxPin, int8_t txPin, bool useUsb0) {
  gUseUsb0 = useUsb0;
  if (gUseUsb0) {
    Serial.begin(baud);
  } else {
    Serial.begin(115200);
    Serial2.begin(baud, SERIAL_8N1, rxPin, txPin);
  }
}

int available() { return port().available(); }

int read() { return port().read(); }

size_t write(const uint8_t* data, size_t len) { return port().write(data, len); }

}  // namespace proto_uart
}  // namespace hal
}  // namespace meister

#endif  // ARDUINO
