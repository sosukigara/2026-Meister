#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "umeonigiri_serial_bridge/foc_bridge_core.hpp"

namespace umeonigiri_serial_bridge {
namespace {

class FakeFocSerial final : public SerialIo {
 public:
  void Write(const uint8_t* data, std::size_t len) override {
    if (throw_on_write) {
      throw std::runtime_error("write failed");
    }
    tx_log.append(reinterpret_cast<const char*>(data), len);
  }
  void Flush() override {}
  void ResetInputBuffer() override {}
  void SetDtr(bool) override {}
  void SetRts(bool) override {}
  std::size_t Read(uint8_t* buf, std::size_t cap, int) override {
    if (throw_on_read) {
      throw std::runtime_error("read failed");
    }
    const std::size_t n = std::min(cap, rx_queue.size());
    if (n > 0) {
      std::memcpy(buf, rx_queue.data(), n);
      rx_queue.erase(0, n);
    }
    return n;
  }

  std::string tx_log;
  std::string rx_queue;
  bool throw_on_write = false;
  bool throw_on_read = false;
};

FocBridgeParams DefaultParams() {
  FocBridgeParams p;
  p.boards[0].port = "/dev/foc_front";
  p.boards[1].port = "/dev/foc_mid";
  p.boards[2].port = "/dev/foc_rear";
  return p;
}

TEST(FocBridgeCoreTest, LinearMpsToMotorRpsMatches14RpsCap) {
  // 14 rps / 20 * pi * 0.10 m = 0.219911 m/s
  const double rps = LinearMpsToMotorRps(0.219911, 0.10, 20.0, 14.0);
  EXPECT_NEAR(rps, 14.0, 0.01);

  // Overspeed is clamped to ±14.0 rps
  EXPECT_DOUBLE_EQ(LinearMpsToMotorRps(0.50, 0.10, 20.0, 14.0), 14.0);
  EXPECT_DOUBLE_EQ(LinearMpsToMotorRps(-0.50, 0.10, 20.0, 14.0), -14.0);
}

TEST(FocBridgeCoreTest, ParseFocLineTelemetryAndFault) {
  const auto tel = ParseFocLine("1.250,1,3.14,6.50,0.42,VEL");
  EXPECT_TRUE(tel.has_telemetry);
  EXPECT_FALSE(tel.is_fault);
  EXPECT_EQ(tel.telemetry.ch, 1);
  EXPECT_NEAR(tel.telemetry.vel_rps, 6.50, 1e-6);

  const auto fault = ParseFocLine("#FAULT CH1 OC_SAT");
  EXPECT_TRUE(fault.is_fault);
  EXPECT_FALSE(fault.has_telemetry);

  const auto role = ParseFocLine("#ROLE FRONT\r");
  EXPECT_EQ(role.role_name, "FRONT");
}

TEST(FocBridgeCoreTest, ArmStepAndCrossBoardFaultStopsAll) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  double now = 10.0;
  FocBridgeCore core(
      DefaultParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        if (port == "/dev/foc_rear") return boards[2];
        return nullptr;
      },
      [&] { return now; });

  EXPECT_FALSE(core.is_armed());
  ASSERT_TRUE(core.ArmAll());
  EXPECT_TRUE(core.is_armed());
  for (const auto& b : boards) {
    EXPECT_NE(b->tx_log.find("C\n"), std::string::npos);
    EXPECT_NE(b->tx_log.find("L 1.00\n"), std::string::npos);
    b->tx_log.clear();
  }

  core.OnCmdVel(0.15, 0.0);
  core.StepControl(now);
  for (const auto& b : boards) {
    EXPECT_NE(b->tx_log.find("M 0\nW "), std::string::npos);
    EXPECT_NE(b->tx_log.find("M 1\nW "), std::string::npos);
    b->tx_log.clear();
  }

  // Fault on MID must disarm and send S to FRONT, MID, and REAR
  boards[1]->rx_queue = "#FAULT VIN_SAG\n";
  std::string fault_msg;
  core.PollRx(1, 0, &fault_msg);
  EXPECT_FALSE(core.is_armed());
  EXPECT_TRUE(core.is_faulted());
  EXPECT_NE(fault_msg.find("MID"), std::string::npos);
  for (const auto& b : boards) {
    EXPECT_NE(b->tx_log.find("S\n"), std::string::npos);
  }
}

TEST(FocBridgeCoreTest, TelemetryUpdatesMeasuredWheelRadPerSec) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  auto params = DefaultParams();
  params.boards[0].invert_m1 = true;

  FocBridgeCore core(
      params,
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [] { return 0.0; });

  boards[0]->rx_queue = "0.10,0,0.0,10.0,0.5,VEL\n0.10,1,0.0,10.0,0.5,VEL\n";
  ASSERT_TRUE(core.PollRx(0, 0));
  const auto rad_s = core.measured_wheel_rad_s();
  // 10 motor rps / 20 gear = 0.5 wheel rps = pi rad/s
  EXPECT_NEAR(rad_s[0], 3.14159265, 1e-4);
  EXPECT_NEAR(rad_s[1], -3.14159265, 1e-4);
}

}  // namespace
}  // namespace umeonigiri_serial_bridge
