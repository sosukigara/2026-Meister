#ifdef ARDUINO

#include "serial_console.h"

#include <Arduino.h>

namespace servo_adjust {

ConsoleResult SerialConsole::Poll(char* out, size_t cap) {
  constexpr size_t kMaxBytesPerPoll = 64;
  for (size_t n = 0; n < kMaxBytesPerPoll && Serial.available() > 0; ++n) {
    const int c = Serial.read();
    if (c < 0) {
      break;
    }
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      const bool over = overflow_ || cap == 0 || length_ + 1 > cap;
      if (!over && out != nullptr) {
        for (size_t i = 0; i < length_; ++i) {
          out[i] = buffer_[i];
        }
        out[length_] = '\0';
      }
      length_ = 0;
      overflow_ = false;
      return over ? ConsoleResult::kOverflow : ConsoleResult::kLine;
    }
    if (length_ + 1 < sizeof(buffer_)) {
      buffer_[length_++] = static_cast<char>(c);
    } else {
      overflow_ = true;
    }
  }
  return ConsoleResult::kNone;
}

}  // namespace servo_adjust

#endif  // ARDUINO
