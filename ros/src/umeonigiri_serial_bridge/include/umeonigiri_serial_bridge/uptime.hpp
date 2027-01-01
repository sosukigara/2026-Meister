#pragma once

#include <cstdint>

namespace umeonigiri_serial_bridge {

inline uint32_t MillisecondsToUptime(uint64_t milliseconds) noexcept {
  return static_cast<uint32_t>(milliseconds);
}

}  // namespace umeonigiri_serial_bridge
