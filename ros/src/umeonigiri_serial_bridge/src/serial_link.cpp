#include "umeonigiri_serial_bridge/serial_io.hpp"

#include <algorithm>
#include <stdexcept>

#include <libserial/SerialPort.h>

namespace umeonigiri_serial_bridge {
namespace {

/// Map integer baud rate to LibSerial::BaudRate enum.
bool ToLibSerialBaud(int baud, LibSerial::BaudRate* out) {
  switch (baud) {
    case 9600: *out = LibSerial::BaudRate::BAUD_9600; return true;
    case 19200: *out = LibSerial::BaudRate::BAUD_19200; return true;
    case 38400: *out = LibSerial::BaudRate::BAUD_38400; return true;
    case 57600: *out = LibSerial::BaudRate::BAUD_57600; return true;
    case 115200: *out = LibSerial::BaudRate::BAUD_115200; return true;
    case 230400: *out = LibSerial::BaudRate::BAUD_230400; return true;
    case 460800: *out = LibSerial::BaudRate::BAUD_460800; return true;
    case 921600: *out = LibSerial::BaudRate::BAUD_921600; return true;
    default: return false;
  }
}

class LibSerialIo final : public SerialIo {
 public:
  LibSerialIo(const std::string& path, int baud, bool control_modem_lines) {
    LibSerial::BaudRate br = LibSerial::BaudRate::BAUD_DEFAULT;
    if (!ToLibSerialBaud(baud, &br)) {
      throw std::invalid_argument("unsupported baud rate: " + std::to_string(baud));
    }
    port_.Open(path);
    try {
      port_.SetBaudRate(br);
      // Deassert DTR/RTS on open; caller manages ESP32 reset.
      if (control_modem_lines) {
        port_.SetDTR(false);
        port_.SetRTS(false);
      }
    } catch (...) {
      // Ensure FD is closed cleanly on configuration failure before unwinding.
      try {
        port_.Close();
      } catch (...) {
      }
      throw;
    }
    rx_buf_.reserve(256);
    rx_rest_.reserve(256);
    tx_buf_.reserve(128);
  }

  std::size_t Read(uint8_t* buf, std::size_t max, int timeout_ms) override {
    if (buf == nullptr || max == 0) {
      return 0;
    }
    rx_buf_.clear();
    if (timeout_ms > 0) {
      // Wait for first byte; timeout means no data yet.
      try {
        port_.Read(rx_buf_, 1, static_cast<std::size_t>(timeout_ms));
      } catch (const LibSerial::ReadTimeout&) {
        return 0;
      }
    }
    // Drain remaining buffered bytes without blocking.
    const int available = port_.GetNumberOfBytesAvailable();
    const std::size_t room = max - rx_buf_.size();
    const std::size_t want =
        std::min(room, static_cast<std::size_t>(std::max(available, 0)));
    if (want > 0) {
      // LibSerial::Read clears the passed DataBuffer, so read into a separate buffer.
      rx_rest_.clear();
      try {
        // Use 1 ms timeout instead of 0 (which blocks until all requested bytes arrive).
        port_.Read(rx_rest_, want, 1);
      } catch (const LibSerial::ReadTimeout&) {
      }
      rx_buf_.insert(rx_buf_.end(), rx_rest_.begin(), rx_rest_.end());
    }
    const std::size_t n = std::min(max, rx_buf_.size());
    std::copy_n(rx_buf_.begin(), n, buf);
    return n;
  }

  void Write(const uint8_t* data, std::size_t len) override {
    if (data == nullptr || len == 0) {
      return;
    }
    tx_buf_.assign(data, data + len);
    port_.Write(tx_buf_);
  }

  void Flush() override { port_.DrainWriteBuffer(); }

  void ResetInputBuffer() override { port_.FlushInputBuffer(); }

  void SetDtr(bool high) override { port_.SetDTR(high); }

  void SetRts(bool high) override { port_.SetRTS(high); }

 private:
  LibSerial::SerialPort port_;
  LibSerial::DataBuffer rx_buf_;
  LibSerial::DataBuffer rx_rest_;
  LibSerial::DataBuffer tx_buf_;
};

}  // namespace

std::unique_ptr<SerialIo> OpenSerialPort(const std::string& path, int baud,
                                         bool control_modem_lines) {
  try {
    return std::make_unique<LibSerialIo>(path, baud, control_modem_lines);
  } catch (const LibSerial::OpenFailed& e) {
    throw std::runtime_error("cannot open " + path + ": " + e.what());
  } catch (const std::invalid_argument& e) {
    throw std::runtime_error("cannot configure " + path + ": " + e.what());
  }
}

}  // namespace umeonigiri_serial_bridge
