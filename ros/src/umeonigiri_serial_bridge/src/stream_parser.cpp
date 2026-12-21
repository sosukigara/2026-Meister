#include "umeonigiri_serial_bridge/stream_parser.hpp"

#include <algorithm>
#include <cstring>

namespace umeonigiri_serial_bridge {

void StreamFrameParser::CompactIfNeeded() noexcept {
  if (head_ == buf_.size()) {
    buf_.clear();
    head_ = 0;
  } else if (head_ >= 256 && head_ * 2 >= buf_.size()) {
    const std::size_t rem = buf_.size() - head_;
    std::memmove(buf_.data(), buf_.data() + head_, rem);
    buf_.resize(rem);
    head_ = 0;
  }
}

void StreamFrameParser::Feed(const uint8_t* data, std::size_t len,
                             std::vector<meister::proto::Frame>* out) {
  namespace proto = meister::proto;
  if (!data || len == 0) {
    return;
  }

  // Process in bounded chunks so large malformed bursts cannot cause unbounded memory growth.
  // Keep any pending partial frame at the tail: cap each chunk to the remaining space
  // instead of clearing the buffer when the next read would cross the bound.
  std::size_t offset = 0;
  while (offset < len) {
    if (buffered() > kMaxBufferedBytes) {
      const std::size_t excess = buffered() - kMaxBufferedBytes;
      head_ += excess;
    }
    if (buffered() >= kMaxBufferedBytes) {
      // Defensive progress guarantee if the parser left a full buffer without a complete frame.
      ++head_;
    }
    const std::size_t room = kMaxBufferedBytes - buffered();
    const std::size_t chunk = std::min(len - offset, room);
    buf_.insert(buf_.end(), data + offset, data + offset + chunk);
    offset += chunk;

    while (buf_.size() > head_) {
      const std::size_t avail = buf_.size() - head_;
      if (buf_[head_] != proto::kHeaderByte) {
        ++head_;
        continue;
      }
      if (avail < 2) {
        break;
      }
      if (buf_[head_ + 1] != proto::kHeaderByte2) {
        ++head_;
        continue;
      }
      if (avail < 3) {
        break;
      }

      const auto type = static_cast<proto::TypeId>(buf_[head_ + 2]);
      if (proto::PayloadSize(type) == 0) {
        // Unknown frame type: advance 1 byte and resync.
        ++head_;
        continue;
      }

      const std::size_t frame_size = proto::FrameSize(type);
      if (avail < frame_size) {
        break;
      }

      proto::Frame frame;
      const proto::ParseResult result =
          proto::ParseFrame(buf_.data() + head_, frame_size, &frame);
      if (result == proto::ParseResult::kOk) {
        head_ += frame_size;
        if (out != nullptr) {
          out->push_back(frame);
        }
      } else {
        // Advance 1 byte to resync so valid frames embedded after a false header are not lost.
        ++head_;
      }
    }

    CompactIfNeeded();
  }
}

}  // namespace umeonigiri_serial_bridge
