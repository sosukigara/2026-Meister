#pragma once

#include <stddef.h>
#include <stdint.h>

namespace meister {
namespace hal {
namespace proto_uart {

void begin();
int available();
int read();
size_t write(const uint8_t* data, size_t len);

}  // namespace proto_uart
}  // namespace hal
}  // namespace meister
