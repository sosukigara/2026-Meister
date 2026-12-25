#pragma once

#include <stddef.h>
#include <stdint.h>

namespace servo_adjust {

enum class ConsoleResult : uint8_t { kNone, kLine, kOverflow };

class SerialConsole {
 public:
  // Non-blocking read: returns one completed line, or kOverflow for an overlong line.
  ConsoleResult Poll(char* out, size_t cap);

 private:
  char buffer_[48] = {};
  size_t length_ = 0;
  bool overflow_ = false;
};

}  // namespace servo_adjust
