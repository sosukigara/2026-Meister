#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "meister_protocol.h"

namespace umeonigiri_serial_bridge {

/// Incremental UART frame parser with O(1) read cursor and periodic compaction.
class StreamFrameParser {
 public:
  /// Upper bound on internal working buffer to prevent unbounded growth on malformed streams.
  static constexpr std::size_t kMaxBufferedBytes = 4096;

  StreamFrameParser() { buf_.reserve(512); }

  void Feed(const uint8_t* data, std::size_t len, std::vector<meister::proto::Frame>* out);

  std::size_t buffered() const noexcept { return buf_.size() - head_; }

  void Clear() noexcept {
    buf_.clear();
    head_ = 0;
  }

 private:
  void CompactIfNeeded() noexcept;

  std::vector<uint8_t> buf_;
  std::size_t head_ = 0;
};

}  // namespace umeonigiri_serial_bridge
