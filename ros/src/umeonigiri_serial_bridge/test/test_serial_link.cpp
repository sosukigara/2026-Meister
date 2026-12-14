#include <gtest/gtest.h>

#include <array>
#include <cstring>
#include <fcntl.h>
#include <atomic>
#include <string>
#include <thread>
#include <unistd.h>

#include "umeonigiri_serial_bridge/serial_io.hpp"

namespace msb = umeonigiri_serial_bridge;

namespace {

/// Test pty pair; holds slave fd open with O_NOCTTY so the tty persists before libserial opens it.
class PtyPair {
 public:
  PtyPair() = default;
  ~PtyPair() {
    if (slave_fd_ >= 0) {
      ::close(slave_fd_);
    }
    if (master_fd_ >= 0) {
      ::close(master_fd_);
    }
  }
  PtyPair(const PtyPair&) = delete;
  PtyPair& operator=(const PtyPair&) = delete;

  bool Open() {
    master_fd_ = posix_openpt(O_RDWR | O_NOCTTY);
    if (master_fd_ < 0) {
      return false;
    }
    if (grantpt(master_fd_) != 0 || unlockpt(master_fd_) != 0) {
      return false;
    }
    const char* name = ptsname(master_fd_);
    if (name == nullptr) {
      return false;
    }
    slave_name_ = name;
    slave_fd_ = ::open(slave_name_.c_str(), O_RDWR | O_NOCTTY);
    return slave_fd_ >= 0;
  }

  int master() const { return master_fd_; }
  const std::string& slave() const { return slave_name_; }

 private:
  int master_fd_ = -1;
  int slave_fd_ = -1;
  std::string slave_name_;
};

void WaitForUart() { usleep(50 * 1000); }

}  // namespace

TEST(SerialLink, ReadReturnsEveryBufferedByte) {
  PtyPair pty;
  ASSERT_TRUE(pty.Open());
  auto io = msb::OpenSerialPort(pty.slave(), msb::kDefaultBaud, /*control_modem_lines=*/false);
  ASSERT_TRUE(io != nullptr);

  std::array<uint8_t, 17> tx{};
  for (std::size_t i = 0; i < tx.size(); ++i) {
    tx[i] = static_cast<uint8_t>(i + 1);
  }
  ASSERT_EQ(::write(pty.master(), tx.data(), tx.size()),
            static_cast<ssize_t>(tx.size()));
  WaitForUart();

  std::array<uint8_t, 64> rx{};
  EXPECT_EQ(io->Read(rx.data(), rx.size(), 100), tx.size());
  EXPECT_EQ(std::memcmp(rx.data(), tx.data(), tx.size()), 0);
}

TEST(SerialLink, ReadWithoutTimeoutDrainsBufferedBytes) {
  PtyPair pty;
  ASSERT_TRUE(pty.Open());
  auto io = msb::OpenSerialPort(pty.slave(), msb::kDefaultBaud, /*control_modem_lines=*/false);
  ASSERT_TRUE(io != nullptr);

  const std::array<uint8_t, 4> tx{{0xA5, 0x01, 0x02, 0x03}};
  ASSERT_EQ(::write(pty.master(), tx.data(), tx.size()),
            static_cast<ssize_t>(tx.size()));
  WaitForUart();

  std::array<uint8_t, 64> rx{};
  EXPECT_EQ(io->Read(rx.data(), rx.size(), 0), tx.size());
  EXPECT_EQ(std::memcmp(rx.data(), tx.data(), tx.size()), 0);
}

TEST(SerialLink, ReadReturnsZeroWhenIdle) {
  PtyPair pty;
  ASSERT_TRUE(pty.Open());
  auto io = msb::OpenSerialPort(pty.slave(), msb::kDefaultBaud, /*control_modem_lines=*/false);
  ASSERT_TRUE(io != nullptr);

  std::array<uint8_t, 64> rx{};
  EXPECT_EQ(io->Read(rx.data(), rx.size(), 20), 0u);
}

TEST(SerialLink, RejectsUnsupportedBaud) {
  PtyPair pty;
  ASSERT_TRUE(pty.Open());
  EXPECT_THROW(msb::OpenSerialPort(pty.slave(), 12345), std::exception);
}

TEST(SerialLink, DoesNotSwallowModemControlFailureByDefault) {
  PtyPair pty;
  ASSERT_TRUE(pty.Open());
  EXPECT_THROW(msb::OpenSerialPort(pty.slave(), msb::kDefaultBaud), std::exception);
}

TEST(SerialLink, WriteAndFlushDeliversAllBytesWithoutDiscarding) {
  PtyPair pty;
  ASSERT_TRUE(pty.Open());
  auto io = msb::OpenSerialPort(pty.slave(), msb::kDefaultBaud, /*control_modem_lines=*/false);
  ASSERT_TRUE(io != nullptr);

  std::array<uint8_t, 30> tx{};
  for (std::size_t i = 0; i < tx.size(); ++i) {
    tx[i] = static_cast<uint8_t>(0x20 + i);
  }
  io->Write(tx.data(), tx.size());
  io->Flush();
  WaitForUart();

  std::array<uint8_t, 64> rx{};
  std::size_t got = 0;
  while (got < tx.size()) {
    const ssize_t n = ::read(pty.master(), rx.data() + got, tx.size() - got);
    ASSERT_GT(n, 0);
    got += static_cast<std::size_t>(n);
  }
  EXPECT_EQ(got, tx.size());
  EXPECT_EQ(std::memcmp(rx.data(), tx.data(), tx.size()), 0);
}

TEST(SerialLink, ConcurrentReadAndWriteAreThreadSafe) {
  PtyPair pty;
  ASSERT_TRUE(pty.Open());
  auto io = msb::OpenSerialPort(pty.slave(), msb::kDefaultBaud, /*control_modem_lines=*/false);
  ASSERT_TRUE(io != nullptr);

  std::atomic<bool> stop{false};
  std::atomic<std::size_t> rx_total{0};
  std::thread rx_thread([&] {
    std::array<uint8_t, 64> buf{};
    while (!stop.load()) {
      rx_total.fetch_add(io->Read(buf.data(), buf.size(), 10));
    }
  });

  // Simultaneously write from host -> PTY slave while sending master -> slave bytes.
  const std::array<uint8_t, 16> tx{{1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16}};
  std::size_t master_rx = 0;
  for (int i = 0; i < 20; ++i) {
    io->Write(tx.data(), tx.size());
    ASSERT_EQ(::write(pty.master(), tx.data(), tx.size()), static_cast<ssize_t>(tx.size()));
    std::array<uint8_t, 64> drain{};
    ssize_t n = ::read(pty.master(), drain.data(), drain.size());
    if (n > 0) {
      master_rx += static_cast<std::size_t>(n);
    }
  }
  io->Flush();
  WaitForUart();
  stop.store(true);
  rx_thread.join();

  EXPECT_EQ(rx_total.load(), tx.size() * 20u);
  EXPECT_GE(master_rx, tx.size());
}
