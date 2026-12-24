#include "umeonigiri_serial_bridge/serial_io.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#ifdef __linux__
#include <linux/serial.h>
#endif
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace umeonigiri_serial_bridge {
namespace {

bool ToPosixBaud(int baud, speed_t* out) {
  switch (baud) {
    case 9600: *out = B9600; return true;
    case 19200: *out = B19200; return true;
    case 38400: *out = B38400; return true;
    case 57600: *out = B57600; return true;
    case 115200: *out = B115200; return true;
    case 230400: *out = B230400; return true;
    case 460800: *out = B460800; return true;
    case 921600: *out = B921600; return true;
    default: return false;
  }
}

std::string ErrnoMessage(const std::string& prefix, int err) {
  return prefix + ": " + std::strerror(err);
}

/// Thread-safe POSIX serial port using independent RX/TX locks so concurrent
/// Read() and Write() threads never race on shared buffers or libserial state.
class PosixSerialIo final : public SerialIo {
 public:
  PosixSerialIo(const std::string& path, int baud, bool control_modem_lines)
      : path_(path) {
    speed_t speed = B0;
    if (!ToPosixBaud(baud, &speed)) {
      throw std::invalid_argument("unsupported baud rate: " + std::to_string(baud));
    }

    fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      throw std::runtime_error(ErrnoMessage("cannot open " + path, errno));
    }

    try {
      struct termios tty {};
      if (::tcgetattr(fd_, &tty) != 0) {
        throw std::runtime_error(ErrnoMessage("tcgetattr failed on " + path, errno));
      }
      ::cfmakeraw(&tty);
      if (::cfsetispeed(&tty, speed) != 0 || ::cfsetospeed(&tty, speed) != 0) {
        throw std::runtime_error(ErrnoMessage("cfsetspeed failed on " + path, errno));
      }
      tty.c_cflag |= (CLOCAL | CREAD);
      // Never drop DTR/RTS on close: HUPCL would reset ESP32 boards when a link is reopened.
      tty.c_cflag &= ~static_cast<tcflag_t>(CSIZE | PARENB | CSTOPB | CRTSCTS | HUPCL);
      tty.c_cflag |= CS8;
      tty.c_cc[VMIN] = 0;
      tty.c_cc[VTIME] = 0;

      if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
        throw std::runtime_error(ErrnoMessage("tcsetattr failed on " + path, errno));
      }

#ifdef __linux__
      // Cut FTDI/USB-UART 16 ms kernel latency timer to ~1 ms (best-effort; cdc_acm ignores it).
      struct serial_struct ser {};
      if (::ioctl(fd_, TIOCGSERIAL, &ser) == 0) {
        ser.flags |= ASYNC_LOW_LATENCY;
        (void)::ioctl(fd_, TIOCSSERIAL, &ser);
      }
#endif

      // Deassert DTR and RTS in a single ioctl so the board never sees a reset pulse.
      if (control_modem_lines) {
        ClearModemLinesLocked();
      }
    } catch (...) {
      if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
      }
      throw;
    }
  }

  ~PosixSerialIo() noexcept override {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  PosixSerialIo(const PosixSerialIo&) = delete;
  PosixSerialIo& operator=(const PosixSerialIo&) = delete;

  std::size_t Read(uint8_t* buf, std::size_t max, int timeout_ms) override {
    if (buf == nullptr || max == 0) {
      return 0;
    }
    std::lock_guard<std::mutex> lock(rx_mutex_);

    bool poll_indicated_input = false;
    if (timeout_ms > 0) {
      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
      for (;;) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
          return 0;
        }
        const int rem_ms = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        struct pollfd pfd {};
        pfd.fd = fd_;
        pfd.events = POLLIN;
        const int rc = ::poll(&pfd, 1, rem_ms > 0 ? rem_ms : 1);
        if (rc < 0) {
          if (errno == EINTR) {
            continue;
          }
          throw std::runtime_error(ErrnoMessage("poll failed on " + path_, errno));
        }
        if (rc == 0) {
          return 0;
        }
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0 &&
            (pfd.revents & POLLIN) == 0) {
          throw std::runtime_error("serial port disconnected on " + path_);
        }
        if ((pfd.revents & POLLIN) != 0) {
          poll_indicated_input = true;
          break;
        }
      }
    }

    // Drain all immediately available bytes up to max without blocking.
    std::size_t total = 0;
    while (total < max) {
      const ssize_t n = ::read(fd_, buf + total, max - total);
      if (n > 0) {
        total += static_cast<std::size_t>(n);
        continue;
      }
      if (n == 0) {
        if (total == 0 && poll_indicated_input) {
          throw std::runtime_error("serial port EOF on " + path_);
        }
        break;
      }
      if (errno == EINTR) {
        continue;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        break;
      }
      throw std::runtime_error(ErrnoMessage("read failed on " + path_, errno));
    }
    return total;
  }

  void Write(const uint8_t* data, std::size_t len) override {
    if (data == nullptr || len == 0) {
      return;
    }
    std::lock_guard<std::mutex> lock(tx_mutex_);
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(150);
    std::size_t written = 0;
    while (written < len) {
      const ssize_t n = ::write(fd_, data + written, len - written);
      if (n > 0) {
        written += static_cast<std::size_t>(n);
        continue;
      }
      if (n == 0) {
        if (std::chrono::steady_clock::now() >= deadline) {
          throw std::runtime_error("write timeout on " + path_);
        }
        throw std::runtime_error("write returned 0 on " + path_);
      }
      if (n < 0 && errno == EINTR) {
        if (std::chrono::steady_clock::now() >= deadline) {
          throw std::runtime_error("write timeout on " + path_);
        }
        continue;
      }
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
          throw std::runtime_error("write timeout on " + path_);
        }
        const int rem_ms = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        struct pollfd pfd {};
        pfd.fd = fd_;
        pfd.events = POLLOUT;
        const int rc = ::poll(&pfd, 1, rem_ms > 0 ? rem_ms : 1);
        if (rc < 0) {
          if (errno == EINTR) {
            continue;
          }
          throw std::runtime_error(ErrnoMessage("poll(POLLOUT) failed on " + path_, errno));
        }
        if (rc == 0) {
          throw std::runtime_error("write timeout on " + path_);
        }
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
          throw std::runtime_error("serial port write hangup on " + path_);
        }
        continue;
      }
      throw std::runtime_error(ErrnoMessage("write failed on " + path_, errno));
    }
  }

  void Flush() override {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    while (::tcdrain(fd_) != 0) {
      if (errno == EINTR) {
        continue;
      }
      throw std::runtime_error(ErrnoMessage("tcdrain failed on " + path_, errno));
    }
  }

  void ResetInputBuffer() override {
    std::lock_guard<std::mutex> lock(rx_mutex_);
    if (::tcflush(fd_, TCIFLUSH) != 0) {
      throw std::runtime_error(ErrnoMessage("tcflush(TCIFLUSH) failed on " + path_, errno));
    }
  }

  void SetDtr(bool high) override {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    SetModemBitLocked(TIOCM_DTR, high);
  }

  void SetRts(bool high) override {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    SetModemBitLocked(TIOCM_RTS, high);
  }

 private:
  void SetModemBitLocked(int bit, bool high) {
    int flags = bit;
    if (::ioctl(fd_, high ? TIOCMBIS : TIOCMBIC, &flags) != 0) {
      throw std::runtime_error(ErrnoMessage("ioctl modem line failed on " + path_, errno));
    }
  }

  void ClearModemLinesLocked() {
    int lines = 0;
    if (::ioctl(fd_, TIOCMGET, &lines) != 0) {
      throw std::runtime_error(ErrnoMessage("ioctl TIOCMGET failed on " + path_, errno));
    }
    lines &= ~(TIOCM_DTR | TIOCM_RTS);
    if (::ioctl(fd_, TIOCMSET, &lines) != 0) {
      throw std::runtime_error(ErrnoMessage("ioctl TIOCMSET failed on " + path_, errno));
    }
  }

  std::string path_;
  int fd_ = -1;
  std::mutex rx_mutex_;
  std::mutex tx_mutex_;
};

}  // namespace

std::unique_ptr<SerialIo> OpenSerialPort(const std::string& path, int baud,
                                         bool control_modem_lines) {
  try {
    return std::make_unique<PosixSerialIo>(path, baud, control_modem_lines);
  } catch (const std::invalid_argument& e) {
    throw std::runtime_error("cannot configure " + path + ": " + e.what());
  }
}

}  // namespace umeonigiri_serial_bridge
