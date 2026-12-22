// SPDX-License-Identifier: MIT
#pragma once

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "umeonigiri_lidar/d500_protocol.hpp"

namespace umeonigiri_lidar {

/// Serial transport for the LD-D500: open/reconnect, poll RX thread, packet extraction.
class D500SerialTransport {
 public:
  using FrameCallback = std::function<void(const D500Frame&)>;

  D500SerialTransport(std::string port, int baud, FrameCallback on_frame,
                      std::function<void()> on_disconnect)
      : port_(std::move(port)),
        baud_(baud),
        on_frame_(std::move(on_frame)),
        on_disconnect_(std::move(on_disconnect)),
        clock_(RCL_SYSTEM_TIME),
        logger_(rclcpp::get_logger("d500_transport")) {}

  ~D500SerialTransport() {
    Stop();
    Close();
  }

  bool connected() const noexcept {
    return serial_connected_.load(std::memory_order_acquire);
  }

  bool Open() {
    if (serial_fd_ >= 0) {
      ::close(serial_fd_);
      serial_fd_ = -1;
    }
    serial_fd_ = ::open(port_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (serial_fd_ < 0) return false;
    termios tty{};
    if (tcgetattr(serial_fd_, &tty) != 0) {
      ::close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }
    cfmakeraw(&tty);
    bool baud_supported = true;
    const speed_t speed = ToTermiosBaud(baud_, baud_supported);
    if (!baud_supported) {
      RCLCPP_WARN(logger_, "Unsupported baudrate %d; falling back to 230400.", baud_);
      baud_ = 230400;
    }
    if (cfsetispeed(&tty, speed) != 0 || cfsetospeed(&tty, speed) != 0) {
      ::close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }
    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 1;
    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
      ::close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }
    tcflush(serial_fd_, TCIFLUSH);
    serial_connected_.store(true, std::memory_order_release);
    return true;
  }

  void Close() noexcept {
    serial_connected_.store(false, std::memory_order_release);
    if (serial_fd_ >= 0) {
      ::close(serial_fd_);
      serial_fd_ = -1;
    }
    rx_buffer_.clear();
    rx_head_ = 0;
    if (on_disconnect_) on_disconnect_();
  }

  void Start() {
    rx_stop_.store(false, std::memory_order_release);
    rx_thread_ = std::thread([this] { PollLoop(); });
  }

  void Stop() {
    {
      std::lock_guard<std::mutex> lock(rx_stop_mutex_);
      rx_stop_.store(true, std::memory_order_release);
    }
    rx_stop_cv_.notify_all();
    if (rx_thread_.joinable()) rx_thread_.join();
  }

 private:
  static speed_t ToTermiosBaud(int baud, bool& supported) noexcept {
    supported = true;
    switch (baud) {
      case 115200: return B115200;
      case 230400: return B230400;
      case 460800: return B460800;
      case 921600: return B921600;
      default: supported = false; return B230400;
    }
  }

  void InterruptibleSleepMs(int total_ms) {
    std::unique_lock<std::mutex> lock(rx_stop_mutex_);
    rx_stop_cv_.wait_for(lock, std::chrono::milliseconds(total_ms), [this]() {
      return rx_stop_.load(std::memory_order_acquire) || !rclcpp::ok();
    });
  }

  void PollLoop() {
    auto last_rx_tp = std::chrono::steady_clock::now();
    constexpr auto kRxStallTimeout = std::chrono::seconds(2);
    while (!rx_stop_.load(std::memory_order_acquire) && rclcpp::ok()) {
      if (serial_fd_ < 0) {
        if (!Open()) {
          RCLCPP_WARN_THROTTLE(logger_, clock_, 5000, "Waiting for LiDAR serial port %s...",
                               port_.c_str());
          InterruptibleSleepMs(500);
          continue;
        }
        last_rx_tp = std::chrono::steady_clock::now();
        RCLCPP_INFO(logger_, "Reconnected LiDAR on %s", port_.c_str());
      }
      pollfd pfd{};
      pfd.fd = serial_fd_;
      pfd.events = POLLIN;
      const int ret = poll(&pfd, 1, 50);
      if (ret < 0) {
        if (errno == EINTR) continue;
        RCLCPP_ERROR_THROTTLE(logger_, clock_, 5000,
                              "LiDAR poll() error (errno=%d); closing port", errno);
        Close();
        InterruptibleSleepMs(500);
        continue;
      }
      if (ret == 0) {
        if (std::chrono::steady_clock::now() - last_rx_tp >= kRxStallTimeout) {
          RCLCPP_WARN_THROTTLE(logger_, clock_, 5000,
                               "LiDAR serial RX stall (>2s with no data); reconnecting");
          Close();
          InterruptibleSleepMs(500);
        }
        continue;
      }
      if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        RCLCPP_WARN_THROTTLE(logger_, clock_, 5000,
                             "LiDAR serial hangup/error (revents=0x%x); reconnecting",
                             static_cast<unsigned>(pfd.revents));
        Close();
        InterruptibleSleepMs(500);
        continue;
      }
      if ((pfd.revents & POLLIN) != 0) {
        if (!ReadLoop()) {
          RCLCPP_WARN_THROTTLE(logger_, clock_, 5000,
                               "LiDAR serial read error/EOF; reconnecting");
          Close();
          InterruptibleSleepMs(500);
        } else {
          last_rx_tp = std::chrono::steady_clock::now();
        }
      }
    }
  }

  bool ReadLoop() {
    if (serial_fd_ < 0) return false;
    uint8_t buffer[1024];
    bool received = false;
    constexpr int kMaxReadsPerPoll = 8;
    for (int reads = 0; reads < kMaxReadsPerPoll &&
                        !rx_stop_.load(std::memory_order_acquire); ++reads) {
      const ssize_t n = ::read(serial_fd_, buffer, sizeof(buffer));
      if (n > 0) {
        CompactRxBufferIfNeeded(rx_buffer_, rx_head_);
        constexpr size_t kMaxRxBufferBytes = 65536;
        if (rx_buffer_.size() - rx_head_ + static_cast<size_t>(n) > kMaxRxBufferBytes) {
          RCLCPP_WARN_THROTTLE(logger_, clock_, 5000,
                               "LiDAR RX buffer overflow (%zu bytes); dropping buffered data",
                               rx_buffer_.size() - rx_head_);
          rx_buffer_.clear();
          rx_head_ = 0;
        }
        rx_buffer_.insert(rx_buffer_.end(), buffer, buffer + n);
        received = true;
        if (static_cast<size_t>(n) < sizeof(buffer)) break;
      } else if (n == 0) {
        return false;
      } else {
        if (errno == EAGAIN || errno == EWOULDBLOCK) break;
        if (errno == EINTR) continue;
        return false;
      }
    }
    if (received) {
      ExtractD500Packets(rx_buffer_, rx_head_,
                         [this](const D500Frame& frame) { on_frame_(frame); });
    }
    return true;
  }

  std::string port_;
  int baud_;
  int serial_fd_{-1};
  FrameCallback on_frame_;
  std::function<void()> on_disconnect_;
  rclcpp::Clock clock_;
  rclcpp::Logger logger_;
  std::atomic<bool> serial_connected_{false};
  std::atomic<bool> rx_stop_{false};
  std::mutex rx_stop_mutex_;
  std::condition_variable rx_stop_cv_;
  std::thread rx_thread_;
  size_t rx_head_{0};
  std::vector<uint8_t> rx_buffer_;
};

}  // namespace umeonigiri_lidar
