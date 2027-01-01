#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hal/feetech_sts_registers.h"

namespace meister {
namespace bus {

using feetech::Endianness;
using feetech::ErrorBit;
using feetech::Instruction;

// All Build* helpers return written byte count, or 0 on invalid params / small buffer.
size_t BuildPing(uint8_t* buf, size_t cap, uint8_t id);
size_t BuildRead(uint8_t* buf, size_t cap, uint8_t id,
                 uint8_t address, uint8_t length);
size_t BuildWrite(uint8_t* buf, size_t cap, uint8_t id,
                  uint8_t address, const uint8_t* data, uint8_t length,
                  Endianness endianness);
// Broadcast WRITE (ID 0xFE): all servos execute without replying. Used for emergency torque OFF.
size_t BuildBroadcastWrite(uint8_t* buf, size_t cap,
                           uint8_t address, const uint8_t* data, uint8_t length,
                           Endianness endianness);
// SYNC_WRITE broadcasts 16-bit little-endian values to multiple IDs.
size_t BuildSyncWrite(uint8_t* buf, size_t cap, uint8_t address,
                      const uint8_t* ids, const uint16_t* values, size_t count);

void SplitWord(uint16_t value, uint8_t* out, Endianness endianness);
uint16_t JoinWord(const uint8_t* bytes, Endianness endianness);

// `data` aliases the parser's internal buffer; copy before the next feed().
struct Status {
  uint8_t id = 0;
  uint8_t error = 0;  // ErrorBit mask
  const uint8_t* data = nullptr;
  uint8_t data_length = 0;
  bool has_error() const { return error != 0; }
};

bool ParseStatus(const uint8_t* buf, size_t len, Status* out);
// A READ request packet is itself a checksum-valid Status-shaped frame (error=READ instruction,
// payload={address, length}); reject it explicitly so a TX echo is never accepted as data.
bool IsReadRequestEcho(const Status& status, uint8_t id, uint8_t address, uint8_t length);
bool IsPingRequestEcho(const Status& status, uint8_t id);
size_t StatusPacketSize(const uint8_t* buf, size_t len);
const char* ErrorName(uint8_t error_bit);

class StatusParser {
 public:
  void feed(const uint8_t* data, size_t len);
  size_t drain(Status* out, size_t max_items);
  size_t pending() const { return buffer_length_ - read_pos_; }
  uint32_t dropped() const { return dropped_; }
  void clear();

 private:
  void compact();

  static constexpr size_t kCapacity = feetech::kMaxPacketSize * 2;
  uint8_t buffer_[kCapacity] = {};
  size_t buffer_length_ = 0;
  size_t read_pos_ = 0;
  uint32_t dropped_ = 0;
};

uint8_t ComputeChecksum(const uint8_t* data, size_t len);

}  // namespace bus
}  // namespace meister
