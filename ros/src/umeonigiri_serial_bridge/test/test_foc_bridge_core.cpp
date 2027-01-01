#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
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
    if (on_write) {
      on_write();
    }
    tx_log.append(reinterpret_cast<const char*>(data), len);
    if (auto_respond) {
      Respond(reinterpret_cast<const char*>(data), len);
    }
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

  void Respond(const char* data, std::size_t len) {
    line_buf.append(data, len);
    std::size_t pos = 0;
    while ((pos = line_buf.find('\n', 0)) != std::string::npos) {
      std::string line = line_buf.substr(0, pos);
      line_buf.erase(0, pos + 1);
      while (!line.empty() && line.back() == '\r') {
        line.pop_back();
      }
      if (line == "R") {
        rx_queue += "#ROLE " + role + "\n";
      } else if (line == "S" || line == "s") {
        rx_queue += "#STOP both\n";
      } else if (line == "M 0") {
        selected_ch = 0;
        rx_queue += "#CH 0\n";
      } else if (line == "M 1") {
        selected_ch = 1;
        rx_queue += "#CH 1\n";
      } else if (!line.empty() && line[0] == 'C') {
        rx_queue += "#M" + std::to_string(selected_ch) + " CAL_OK 0.0000 rad\n";
      }
    }
  }

  std::string tx_log;
  std::string rx_queue;
  std::string role = "FRONT";
  std::string line_buf;
  int selected_ch = 0;
  bool auto_respond = true;
  bool throw_on_write = false;
  bool throw_on_read = false;
  std::function<void()> on_write;
};

class WriteGate {
 public:
  void BlockOnce() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!block_once_) {
      return;
    }
    block_once_ = false;
    entered_ = true;
    cv_.notify_all();
    cv_.wait(lock, [this] { return released_; });
  }
  void WaitUntilEntered() {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [this] { return entered_; });
  }
  void Release() {
    std::lock_guard<std::mutex> lock(mutex_);
    released_ = true;
    cv_.notify_all();
  }

 private:
  std::mutex mutex_;
  std::condition_variable cv_;
  bool block_once_ = true;
  bool entered_ = false;
  bool released_ = false;
};

FocBridgeParams DefaultParams() {
  FocBridgeParams p;
  p.protocol = FocProtocol::kAscii;
  p.boards[0].port = "/dev/foc_front";
  p.boards[1].port = "/dev/foc_mid";
  p.boards[2].port = "/dev/foc_rear";
  p.arm_settle_s = 0.0;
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
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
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
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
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

TEST(FocBridgeCoreTest, CooperativeSyncSlowsAllWheelsWhenOneWheelLags) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  auto params = DefaultParams();
  params.max_motor_rps = 6.0;
  double now = 5.0;
  FocBridgeCore core(
      params,
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [&] { return now; });

  ASSERT_TRUE(core.ArmAll());
  // Command straight forward at max_motor_rps = 6.0 on all 6 wheels.
  core.OnCmdVel(0.22, 0.0);
  // First tick establishes the previous sent command (no lag ratio on the first tick).
  core.StepControl(now);
  // Front-left (ch 0) is lagging at 50% speed (3.0 / 6.0 = 0.50 < 0.65 threshold).
  boards[0]->rx_queue = "5.000,0,1.0,3.000,1.40,OPENLOOP_PLANB\n";
  ASSERT_TRUE(core.PollRx(0, 0));

  for (auto& b : boards) b->tx_log.clear();
  core.StepControl(now);

  EXPECT_NEAR(core.last_sync_scale(), 0.50, 1e-3);
  for (const auto& b : boards) {
    // All 6 wheels should be scaled down uniformly from 6.000 to 3.000 rps.
    EXPECT_NE(b->tx_log.find("W 3.000\n"), std::string::npos);
  }
}

TEST(FocBridgeCoreTest, CooperativeSyncSlowsAllWheelsOnResyncMode) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  auto params = DefaultParams();
  params.max_motor_rps = 6.0;
  double now = 8.0;
  FocBridgeCore core(
      params,
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [&] { return now; });

  ASSERT_TRUE(core.ArmAll());
  core.OnCmdVel(0.22, 0.0);
  boards[2]->rx_queue = "8.000,1,2.0,5.500,1.50,RESYNC\n";
  ASSERT_TRUE(core.PollRx(2, 0));

  for (auto& b : boards) b->tx_log.clear();
  core.StepControl(now);

  EXPECT_NEAR(core.last_sync_scale(), params.sync_slowdown_min_scale, 1e-3);
  for (const auto& b : boards) {
    // 6.000 * 0.40 = 2.400 rps on all 6 wheels while rear-right resyncs.
    EXPECT_NE(b->tx_log.find("W 2.400\n"), std::string::npos);
  }
}

TEST(FocBridgeCoreTest, FaultClearedDoesNotTriggerFaultOrEstop) {
  const auto cleared = ParseFocLine("#FAULT_CLEARED");
  EXPECT_FALSE(cleared.is_fault);
  EXPECT_FALSE(cleared.has_telemetry);

  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  FocBridgeCore core(
      DefaultParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [] { return 1.0; });

  ASSERT_TRUE(core.ArmAll());
  boards[0]->rx_queue = "#FAULT_CLEARED\n";
  std::string fault_msg;
  ASSERT_TRUE(core.PollRx(0, 0, &fault_msg));
  EXPECT_TRUE(core.is_armed());
  EXPECT_FALSE(core.is_faulted());
  EXPECT_TRUE(fault_msg.empty());
}

TEST(FocBridgeCoreTest, NonFiniteCmdVelIsIgnoredAndFormatSanitizesNaN) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_EQ(FormatWheelVelocityCommands(nan, inf), "M 0\nW 0.000\nM 1\nW 0.000\n");

  FocBridgeCore core(
      DefaultParams(),
      [](const std::string&, int) -> std::shared_ptr<SerialIo> {
        return std::make_shared<FakeFocSerial>();
      },
      [] { return 1.0; });
  core.OnCmdVel(0.10, 0.0);
  const auto before = core.target_motor_rps();
  core.OnCmdVel(nan, 0.0);
  core.OnCmdVel(0.10, inf);
  EXPECT_EQ(core.target_motor_rps(), before);
}

TEST(FocBridgeCoreTest, TurningWithLowerMaxMotorRpsPreservesDifferentialRatio) {
  auto params = DefaultParams();
  params.kinematics.max_linear_vel_mps = 0.396;
  params.max_motor_rps = 6.0;
  FocBridgeCore core(
      params,
      [](const std::string&, int) -> std::shared_ptr<SerialIo> {
        return std::make_shared<FakeFocSerial>();
      },
      [] { return 1.0; });

  core.OnCmdVel(0.30, 0.30);
  const auto rps = core.target_motor_rps();
  // Outer right wheel saturates at 6.0 rps, inner left wheel remains strictly slower.
  EXPECT_NEAR(rps[1], 6.0, 0.05);
  EXPECT_LT(rps[0], rps[1] - 0.5);
  EXPECT_GT(rps[0], 0.0);
}

TEST(FocBridgeCoreTest, DropLinkClearsPartialRxBufferSoReconnectDetectsFault) {
  auto first_front = std::make_shared<FakeFocSerial>();
  auto second_front = std::make_shared<FakeFocSerial>();
  auto mid = std::make_shared<FakeFocSerial>();
  auto rear = std::make_shared<FakeFocSerial>();
  first_front->role = "FRONT";
  second_front->role = "FRONT";
  mid->role = "MID";
  rear->role = "REAR";
  int front_opens = 0;
  double now = 1.0;

  FocBridgeCore core(
      DefaultParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") {
          return (++front_opens == 1) ? first_front : second_front;
        }
        if (port == "/dev/foc_mid") return mid;
        return rear;
      },
      [&] { return now; });

  ASSERT_TRUE(core.ArmAll());
  // Partial line with no newline before disconnect.
  first_front->rx_queue = "1.00,0,0.0,";
  ASSERT_TRUE(core.PollRx(0, 0));

  first_front->throw_on_read = true;
  EXPECT_FALSE(core.PollRx(0, 0));

  // Reconnect after backoff and receive a fault line immediately.
  now += 3.0;
  second_front->rx_queue = "#FAULT VIN_SAG\n";
  std::string fault_msg;
  ASSERT_TRUE(core.PollRx(0, 0, &fault_msg));
  EXPECT_TRUE(core.is_faulted());
  EXPECT_NE(fault_msg.find("VIN_SAG"), std::string::npos);
}

TEST(FocBridgeCoreTest, CooperativeSyncGuardsNonPositiveMinTargetRps) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  auto params = DefaultParams();
  params.sync_min_target_rps = 0.0;
  double now = 2.0;
  FocBridgeCore core(
      params,
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [&] { return now; });

  ASSERT_TRUE(core.ArmAll());
  core.OnCmdVel(0.0, 0.0);
  boards[0]->rx_queue = "2.000,0,0.0,0.000,0.00,IDLE\n";
  ASSERT_TRUE(core.PollRx(0, 0));

  core.StepControl(now);
  EXPECT_DOUBLE_EQ(core.last_sync_scale(), 1.0);
}

TEST(FocBridgeCoreTest, GuardAndOcTotalLinesTriggerFaultAndCrossBoardEstop) {
  const auto guard = ParseFocLine("#GUARD main loop stalled, gates off. S to clear.");
  EXPECT_TRUE(guard.is_fault);
  EXPECT_FALSE(guard.has_telemetry);

  const auto oc_total = ParseFocLine("#OC_TOTAL board current trip, I_tot=8.50 A");
  EXPECT_TRUE(oc_total.is_fault);
  EXPECT_FALSE(oc_total.has_telemetry);

  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  FocBridgeCore core(
      DefaultParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [] { return 1.0; });

  ASSERT_TRUE(core.ArmAll());
  for (auto& b : boards) b->tx_log.clear();

  boards[0]->rx_queue = "#GUARD main loop stalled\n";
  std::string fault_msg;
  ASSERT_TRUE(core.PollRx(0, 0, &fault_msg));
  EXPECT_FALSE(core.is_armed());
  EXPECT_TRUE(core.is_faulted());
  EXPECT_NE(fault_msg.find("#GUARD"), std::string::npos);
  for (const auto& b : boards) {
    EXPECT_NE(b->tx_log.find("S\n"), std::string::npos);
  }
}

TEST(FocBridgeCoreTest, ParseFocLineRejectsNonFiniteTelemetry) {
  EXPECT_FALSE(ParseFocLine("1.0,0,0.0,nan,0.5,VEL").has_telemetry);
  EXPECT_FALSE(ParseFocLine("1.0,0,0.0,inf,0.5,VEL").has_telemetry);
  EXPECT_FALSE(ParseFocLine("1.0,0,0.0,-inf,0.5,VEL").has_telemetry);
  EXPECT_FALSE(ParseFocLine("nan,0,0.0,1.0,0.5,VEL").has_telemetry);
}

TEST(FocBridgeCoreTest, ArmSettleWindowGatesStepControlAndClampsCurrentLimit) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  auto params = DefaultParams();
  params.current_limit_a = 4.5;  // Must clamp to 2.50 A
  params.arm_settle_s = 2.5;
  double now = 10.0;
  FocBridgeCore core(
      params,
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [&] { return now; });

  ASSERT_TRUE(core.ArmAll());
  for (const auto& b : boards) {
    EXPECT_NE(b->tx_log.find("L 2.50\n"), std::string::npos);
    b->tx_log.clear();
  }

  core.OnCmdVel(0.15, 0.0);
  now = 11.0;
  core.StepControl(now);
  for (const auto& b : boards) {
    EXPECT_TRUE(b->tx_log.empty());
  }

  now = 12.6;
  core.OnCmdVel(0.15, 0.0);
  core.StepControl(now);
  for (const auto& b : boards) {
    EXPECT_NE(b->tx_log.find("M 0\nW "), std::string::npos);
  }
}

TEST(FocBridgeCoreTest, DropLinkResetsMeasuredWheelVelocityAndResyncFlag) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  double now = 5.0;
  FocBridgeCore core(
      DefaultParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [&] { return now; });

  ASSERT_TRUE(core.ArmAll());
  boards[0]->rx_queue = "5.000,0,0.0,10.0,0.5,RESYNC\n5.000,1,0.0,8.0,0.5,VEL\n";
  ASSERT_TRUE(core.PollRx(0, 0));
  EXPECT_GT(core.measured_wheel_rad_s()[0], 1.0);
  EXPECT_GT(core.measured_wheel_rad_s()[1], 1.0);

  boards[0]->throw_on_read = true;
  EXPECT_FALSE(core.PollRx(0, 0));
  EXPECT_DOUBLE_EQ(core.measured_wheel_rad_s()[0], 0.0);
  EXPECT_DOUBLE_EQ(core.measured_wheel_rad_s()[1], 0.0);
}

TEST(FocBridgeCoreTest, StepControlFailsSafeToZeroOnNonFiniteClock) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  double now = 10.0;
  FocBridgeCore core(
      DefaultParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [&] { return now; });

  ASSERT_TRUE(core.ArmAll());
  core.OnCmdVel(0.20, 0.0);
  for (auto& b : boards) b->tx_log.clear();

  core.StepControl(std::numeric_limits<double>::quiet_NaN());
  for (const auto& b : boards) {
    EXPECT_EQ(b->tx_log, "M 0\nW 0.000\nM 1\nW 0.000\n");
  }
}

TEST(FocBridgeCoreTest, LinearMpsAndMotorRpsGuardNonFiniteParameters) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(LinearMpsToMotorRps(0.1, nan, 20.0, 14.0), std::invalid_argument);
  EXPECT_THROW(LinearMpsToMotorRps(0.1, 0.18, nan, 14.0), std::invalid_argument);
  EXPECT_THROW(LinearMpsToMotorRps(0.1, 0.18, 20.0, nan), std::invalid_argument);
  EXPECT_DOUBLE_EQ(MotorRpsToWheelRadPerSec(nan, 20.0), 0.0);
  EXPECT_DOUBLE_EQ(MotorRpsToWheelRadPerSec(5.0, nan), 0.0);
}

TEST(FocBridgeCoreTest, CooperativeSyncGuardsNonFiniteConfigParameters) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  auto params = DefaultParams();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  params.sync_slowdown_min_scale = nan;
  params.sync_lag_threshold_ratio = nan;
  params.sync_stale_timeout_s = nan;
  double now = 5.0;
  FocBridgeCore core(
      params,
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [&] { return now; });

  ASSERT_TRUE(core.ArmAll());
  core.OnCmdVel(0.20, 0.0);
  boards[0]->rx_queue = "5.000,0,1.0,1.000,1.00,VEL\n";
  ASSERT_TRUE(core.PollRx(0, 0));
  core.StepControl(now);
  EXPECT_TRUE(std::isfinite(core.last_sync_scale()));
  EXPECT_GE(core.last_sync_scale(), 0.1);
  EXPECT_LE(core.last_sync_scale(), 1.0);
}

TEST(FocBridgeCoreTest, PollRxBoundsBufferOnMalformedStreamAndHandlesFaultWriteThrow) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  FocBridgeCore core(
      DefaultParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [] { return 1.0; });

  ASSERT_TRUE(core.ArmAll());
  // Fill rx buffer to exact 8192-byte cap without newline; next read overflows & resets cleanly.
  boards[0]->rx_queue = std::string(8192, 'X');
  while (!boards[0]->rx_queue.empty()) {
    ASSERT_TRUE(core.PollRx(0, 0));
  }
  boards[0]->throw_on_write = true;
  boards[0]->rx_queue = "#FAULT OVERCURRENT\n";
  std::string fault_msg;
  ASSERT_TRUE(core.PollRx(0, 0, &fault_msg));
  EXPECT_FALSE(core.is_armed());
  EXPECT_TRUE(core.is_faulted());
  EXPECT_NE(fault_msg.find("OVERCURRENT"), std::string::npos);
}

TEST(FocBridgeCoreTest, TreatsCalibrationAndAlignFailureAsFault) {
  const auto cal_fail = ParseFocLine("#CAL_FAIL");
  EXPECT_TRUE(cal_fail.is_fault);
  EXPECT_FALSE(cal_fail.has_telemetry);

  const auto align_fail = ParseFocLine("#ALIGN_FAIL CH0");
  EXPECT_TRUE(align_fail.is_fault);
  EXPECT_FALSE(align_fail.has_telemetry);
}

TEST(FocBridgeCoreTest, ConcurrentStopDuringStepControlWritesStopLast) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  double now = 10.0;
  FocBridgeCore core(
      DefaultParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [&] { return now; });
  ASSERT_TRUE(core.ArmAll());
  for (const auto& b : boards) b->tx_log.clear();

  WriteGate gate;
  boards[0]->on_write = [&gate] { gate.BlockOnce(); };
  core.OnCmdVel(0.15, 0.0);

  std::thread step_thread([&] { core.StepControl(now); });
  gate.WaitUntilEntered();

  // StopAll increments the generation and blocks on tx_mtx_ until the in-flight batch ends.
  std::thread stop_thread([&] { core.StopAll(); });
  for (int i = 0; i < 20; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  gate.Release();
  step_thread.join();
  stop_thread.join();

  EXPECT_FALSE(core.is_armed());
  for (const auto& b : boards) {
    ASSERT_FALSE(b->tx_log.empty());
    EXPECT_EQ(b->tx_log.rfind("S\n"), b->tx_log.size() - 2)
        << "board tx_log does not end with S: " << b->tx_log;
    const auto last_w = b->tx_log.rfind("W ");
    const auto last_s = b->tx_log.rfind("S\n");
    EXPECT_TRUE(last_w == std::string::npos || last_s == std::string::npos || last_s > last_w)
        << "W frame written after stop: " << b->tx_log;
  }
}

TEST(FocBridgeCoreTest, ConcurrentFaultDuringArmNeverLeavesMotorsArmed) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  WriteGate gate;
  boards[0]->on_write = [&gate] { gate.BlockOnce(); };
  FocBridgeCore core(
      DefaultParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [] { return 1.0; });

  bool arm_ok = true;
  std::string arm_error;
  std::thread arm_thread([&] { arm_ok = core.ArmAll(&arm_error); });
  gate.WaitUntilEntered();

  boards[1]->rx_queue = "#FAULT VIN_SAG\n";
  std::string fault_msg;
  std::thread poll_thread([&] { core.PollRx(1, 0, &fault_msg); });
  for (int i = 0; i < 2000 && !core.is_faulted(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_TRUE(core.is_faulted());
  gate.Release();
  arm_thread.join();
  poll_thread.join();

  EXPECT_FALSE(arm_ok);
  EXPECT_NE(arm_error.find("aborted"), std::string::npos);
  EXPECT_FALSE(core.is_armed());
  EXPECT_TRUE(core.is_faulted());
  EXPECT_NE(fault_msg.find("VIN_SAG"), std::string::npos);
}

TEST(FocBridgeCoreTest, CooperativeSyncDoesNotStickAtMinScaleWhenWheelTracksScaledCommand) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  auto params = DefaultParams();
  params.max_motor_rps = 6.0;
  double now = 5.0;
  FocBridgeCore core(
      params,
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [&] { return now; });

  ASSERT_TRUE(core.ArmAll());
  core.OnCmdVel(0.22, 0.0);
  core.StepControl(now);  // prev sent = 6.0 rps
  boards[0]->rx_queue = "5.000,0,1.0,3.000,1.40,OPENLOOP_PLANB\n";
  ASSERT_TRUE(core.PollRx(0, 0));
  core.StepControl(now);
  ASSERT_NEAR(core.last_sync_scale(), 0.50, 1e-3);  // scaled all wheels to 3.0

  // Wheel now tracks the scaled command (measured 3.0 vs previous sent 3.0): release to 1.0.
  boards[0]->rx_queue = "5.020,0,1.0,3.000,1.40,OPENLOOP_PLANB\n";
  ASSERT_TRUE(core.PollRx(0, 0));
  for (auto& b : boards) b->tx_log.clear();
  now = 5.02;
  core.StepControl(now);
  EXPECT_DOUBLE_EQ(core.last_sync_scale(), 1.0);
  for (const auto& b : boards) {
    EXPECT_NE(b->tx_log.find("W 6.000\n"), std::string::npos);
  }
}

TEST(FocBridgeCoreTest, CooperativeSyncSuppressedDuringTargetAcceleration) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  auto params = DefaultParams();
  params.max_motor_rps = 6.0;
  double now = 5.0;
  FocBridgeCore core(
      params,
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [&] { return now; });

  ASSERT_TRUE(core.ArmAll());
  core.OnCmdVel(0.11, 0.0);  // ~3 rps target
  core.StepControl(now);
  core.OnCmdVel(0.22, 0.0);  // target rises to 6 rps -> acceleration window
  boards[0]->rx_queue = "5.000,0,1.0,1.000,1.40,OPENLOOP_PLANB\n";
  ASSERT_TRUE(core.PollRx(0, 0));
  for (auto& b : boards) b->tx_log.clear();
  core.StepControl(now);
  EXPECT_DOUBLE_EQ(core.last_sync_scale(), 1.0);
  for (const auto& b : boards) {
    EXPECT_NE(b->tx_log.find("W 6.000\n"), std::string::npos);
  }
}

TEST(FocBridgeCoreTest, ArmAllRoleMismatchFailsClosedAndStopsAllBoards) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "FRONT";  // wrong: MID port flashed with FRONT firmware
  boards[2]->role = "REAR";
  FocBridgeCore core(
      DefaultParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [] { return 1.0; });

  std::string error;
  EXPECT_FALSE(core.ArmAll(&error));
  EXPECT_NE(error.find("role mismatch"), std::string::npos);
  EXPECT_FALSE(core.is_armed());
  EXPECT_TRUE(core.is_faulted());
  // Every board whose link was opened before the mismatch receives S; board 2 is untouched.
  for (std::size_t i = 0; i < 2; ++i) {
    EXPECT_NE(boards[i]->tx_log.find("S\n"), std::string::npos);
  }
  EXPECT_EQ(boards[2]->tx_log.find("C\n"), std::string::npos);
}

TEST(FocBridgeCoreTest, PollRxRoleMismatchTriggersImmediateEstop) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  FocBridgeCore core(
      DefaultParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [] { return 1.0; });
  ASSERT_TRUE(core.ArmAll());
  for (auto& b : boards) b->tx_log.clear();
  boards[0]->rx_queue = "#ROLE REAR\n";
  std::string fault;
  ASSERT_TRUE(core.PollRx(0, 0, &fault));
  EXPECT_NE(fault.find("mismatch"), std::string::npos);
  EXPECT_FALSE(core.is_armed());
  EXPECT_TRUE(core.is_faulted());
  for (const auto& b : boards) {
    EXPECT_NE(b->tx_log.find("S\n"), std::string::npos);
  }
}

namespace {

std::vector<sl_proto::Frame> DecodeAllSlFrames(const std::string& bytes) {
  sl_proto::StreamDecoder dec;
  std::vector<sl_proto::Frame> out;
  for (unsigned char c : bytes) {
    sl_proto::Frame f;
    if (dec.feedByte(static_cast<uint8_t>(c), &f)) {
      out.push_back(f);
    }
  }
  return out;
}

FocBridgeParams BinaryParams() {
  FocBridgeParams p;
  p.boards[0].port = "/dev/foc_front";
  p.boards[1].port = "/dev/foc_mid";
  p.boards[2].port = "/dev/foc_rear";
  p.current_limit_a = 1.5;
  p.arm_settle_s = 0.0;
  return p;
}

}  // namespace

TEST(FocBridgeCoreTest, BinarySlProtoDefaultsMatch460800) {
  FocBridgeParams p;
  EXPECT_EQ(p.baud, 460800);
  EXPECT_EQ(p.protocol, FocProtocol::kBinarySlProto);
}

TEST(FocBridgeCoreTest, BinarySlProtoArmStepAndEstopFrames) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  double now = 10.0;
  int seen_baud = 0;
  FocBridgeCore core(
      BinaryParams(),
      [&](const std::string& port, int baud) -> std::shared_ptr<SerialIo> {
        seen_baud = baud;
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [&] { return now; });

  std::string err;
  ASSERT_TRUE(core.ArmAll(&err)) << err;
  EXPECT_EQ(seen_baud, 460800);
  EXPECT_TRUE(core.is_armed());
  for (const auto& b : boards) {
    const auto frames = DecodeAllSlFrames(b->tx_log);
    ASSERT_GE(frames.size(), 3u);
    EXPECT_EQ(frames[0].type, sl_proto::kCmdEstop);
    bool engage = true;
    uint8_t reason = 99;
    ASSERT_TRUE(sl_proto::DecodeEstop(frames[0], &engage, &reason));
    EXPECT_FALSE(engage);

    EXPECT_EQ(frames[1].type, sl_proto::kCmdConfig);
    sl_proto::ConfigCommand cfg;
    ASSERT_TRUE(sl_proto::DecodeConfig(frames[1], &cfg));
    EXPECT_EQ(cfg.phase_lim_ma, 1500);
    EXPECT_EQ(cfg.power_profile, 1);

    EXPECT_EQ(frames[2].type, sl_proto::kCmdDualVel);
    sl_proto::DualVelCommand idle;
    ASSERT_TRUE(sl_proto::DecodeDualVel(frames[2], &idle));
    EXPECT_EQ(idle.flags, 0);
    b->tx_log.clear();
  }

  core.OnCmdVel(0.20, 0.0);
  core.StepControl(now + 0.05);
  for (const auto& b : boards) {
    const auto frames = DecodeAllSlFrames(b->tx_log);
    ASSERT_EQ(frames.size(), 1u);
    ASSERT_EQ(frames[0].type, sl_proto::kCmdDualVel);
    sl_proto::DualVelCommand cmd;
    ASSERT_TRUE(sl_proto::DecodeDualVel(frames[0], &cmd));
    EXPECT_GT(cmd.m0_rps_x100, 0);
    EXPECT_GT(cmd.m1_rps_x100, 0);
    EXPECT_EQ(cmd.flags, static_cast<uint8_t>(sl_proto::kCmdDualVelArm |
                                              sl_proto::kCmdDualVelProfileLipo));
    b->tx_log.clear();
  }

  core.EmergencyStopAll();
  EXPECT_FALSE(core.is_armed());
  for (const auto& b : boards) {
    const auto frames = DecodeAllSlFrames(b->tx_log);
    ASSERT_EQ(frames.size(), 1u);
    ASSERT_EQ(frames[0].type, sl_proto::kCmdEstop);
    bool engage = false;
    uint8_t reason = 0;
    ASSERT_TRUE(sl_proto::DecodeEstop(frames[0], &engage, &reason));
    EXPECT_TRUE(engage);
  }
}

TEST(FocBridgeCoreTest, BinarySlProtoPollRxDualStateResyncAndBadCrc) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  double now = 10.0;
  FocBridgeCore core(
      BinaryParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [&] { return now; });
  ASSERT_TRUE(core.ArmAll());

  sl_proto::DualStateFeedback fb;
  fb.m0.vel_rps_x100 = 400;  // 4.00 motor rps
  fb.m0.st_flags = 0x06;     // enabled + closed_loop
  fb.m1.vel_rps_x100 = 400;
  fb.m1.st_flags = 0x0A;     // enabled + resync
  uint8_t buf[sl_proto::kMaxFrameSize];
  const std::size_t n = sl_proto::EncodeDualState(buf, sizeof(buf), 1, fb);
  ASSERT_GT(n, 0u);

  // Prepend a corrupted frame (bad CRC) followed by the valid frame.
  uint8_t corrupt[sl_proto::kMaxFrameSize];
  std::memcpy(corrupt, buf, n);
  corrupt[n - 1] ^= 0xFF;
  boards[0]->rx_queue.append(reinterpret_cast<const char*>(corrupt), n);
  boards[0]->rx_queue.append(reinterpret_cast<const char*>(buf), n);

  std::string fault;
  ASSERT_TRUE(core.PollRx(0, 0, &fault));
  EXPECT_TRUE(fault.empty());
  EXPECT_FALSE(core.is_faulted());
  EXPECT_TRUE(core.has_fresh_wheel_feedback(now));
  const auto rad_s = core.measured_wheel_rad_s();
  EXPECT_NEAR(rad_s[0], MotorRpsToWheelRadPerSec(4.0, 20.0), 1e-4);
  EXPECT_NEAR(rad_s[1], MotorRpsToWheelRadPerSec(4.0, 20.0), 1e-4);

  // RESYNC bit on M1 must trigger cooperative slowdown to min_scale (0.40).
  core.OnCmdVel(0.20, 0.0);
  core.StepControl(now + 0.05);
  EXPECT_NEAR(core.last_sync_scale(), 0.40, 1e-6);
}

TEST(FocBridgeCoreTest, BinarySlProtoPollRxFaultEventTriggersEstop) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  FocBridgeCore core(
      BinaryParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [] { return 10.0; });
  ASSERT_TRUE(core.ArmAll());
  for (auto& b : boards) b->tx_log.clear();

  sl_proto::FaultEvent ev;
  ev.ch = 1;
  ev.fault_code = sl_proto::kFaultOverCurrent;
  uint8_t buf[sl_proto::kMaxFrameSize];
  const std::size_t n = sl_proto::EncodeFaultEvent(buf, sizeof(buf), 7, ev);
  boards[1]->rx_queue.append(reinterpret_cast<const char*>(buf), n);

  std::string fault;
  ASSERT_TRUE(core.PollRx(1, 0, &fault));
  EXPECT_NE(fault.find("#SL_FAULT"), std::string::npos);
  EXPECT_FALSE(core.is_armed());
  EXPECT_TRUE(core.is_faulted());
  for (const auto& b : boards) {
    const auto frames = DecodeAllSlFrames(b->tx_log);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].type, sl_proto::kCmdEstop);
  }
}

TEST(FocBridgeCoreTest, BinarySlProtoRoleQuerySurvivesInterleavedBinaryTelemetry) {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  // Simulate streaming binary telemetry already in RX before #ROLE arrives.
  sl_proto::DualStateFeedback fb;
  uint8_t buf[sl_proto::kMaxFrameSize];
  const std::size_t n = sl_proto::EncodeDualState(buf, sizeof(buf), 2, fb);
  boards[0]->rx_queue.append(reinterpret_cast<const char*>(buf), n);

  FocBridgeCore core(
      BinaryParams(),
      [&](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        return boards[2];
      },
      [] { return 10.0; });
  std::string err;
  EXPECT_TRUE(core.ArmAll(&err)) << err;
}

namespace {

std::array<std::shared_ptr<FakeFocSerial>, 3> MakeBoardsForCallbacks() {
  std::array<std::shared_ptr<FakeFocSerial>, 3> boards = {
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
      std::make_shared<FakeFocSerial>(),
  };
  boards[0]->role = "FRONT";
  boards[1]->role = "MID";
  boards[2]->role = "REAR";
  return boards;
}

std::unique_ptr<FocBridgeCore> MakeBinaryCoreForCallbacks(
    const std::array<std::shared_ptr<FakeFocSerial>, 3>& boards, double* now_s) {
  return std::make_unique<FocBridgeCore>(
      BinaryParams(),
      [&boards](const std::string& port, int) -> std::shared_ptr<SerialIo> {
        if (port == "/dev/foc_front") return boards[0];
        if (port == "/dev/foc_mid") return boards[1];
        if (port == "/dev/foc_rear") return boards[2];
        return nullptr;
      },
      [now_s] { return *now_s; });
}

sl_proto::DualStateFeedback SampleDualStateFeedback() {
  sl_proto::DualStateFeedback fb;
  fb.m0.wheel_mrad = -123456;
  fb.m0.vel_rps_x100 = -1234;
  fb.m0.iq_ma = -567;
  fb.m0.id_ma = 321;
  fb.m0.st_flags = 0x06;
  fb.m1.wheel_mrad = 654321;
  fb.m1.vel_rps_x100 = 4321;
  fb.m1.iq_ma = 765;
  fb.m1.id_ma = -432;
  fb.m1.st_flags = 0x0A;
  fb.vin_mv = 11700;
  fb.ibus_ma = 1234;
  fb.thermal_pct = 42;
  fb.fault_code = sl_proto::kFaultNone;
  fb.rx_crc_err = 7;
  return fb;
}

sl_proto::DebugStateFeedback SampleDebugFeedback() {
  sl_proto::DebugStateFeedback fb;
  fb.ch[0].vel_cmd_rps_x100 = -1111;
  fb.ch[0].vel_obs_rps_x100 = 2222;
  fb.ch[0].vq_mv = -3333;
  fb.ch[0].vd_mv = 4444;
  fb.ch[0].iq_cmd_ma = -5555;
  fb.ch[0].id_cmd_ma = 6666;
  fb.ch[0].iq_ma = -7777;
  fb.ch[0].id_ma = 888;
  fb.ch[0].ilim_ma = 9999;
  fb.ch[0].peak_ma = 11111;
  fb.ch[0].integrator_ma = -2222;
  fb.ch[0].outer_trim_rps_x100 = 3333;
  fb.ch[0].phase_err_cdeg = -4444;
  fb.ch[0].as5600_raw = 5555;
  fb.ch[0].flux_permille = 666;
  fb.ch[0].disturb_d_mv = -777;
  fb.ch[0].theta_flux_cdeg = 12345;
  fb.ch[0].state = 3;
  fb.ch[0].flags = 0xA5;
  fb.ch[0].resync_count = 9;
  fb.ch[0].fault_reason = 2;
  fb.ch[1].vel_cmd_rps_x100 = 1212;
  fb.ch[1].vel_obs_rps_x100 = -2323;
  fb.ch[1].vq_mv = 3434;
  fb.ch[1].vd_mv = -4545;
  fb.ch[1].iq_cmd_ma = 5656;
  fb.ch[1].id_cmd_ma = -6767;
  fb.ch[1].iq_ma = 7878;
  fb.ch[1].id_ma = -898;
  fb.ch[1].ilim_ma = 1010;
  fb.ch[1].peak_ma = 12121;
  fb.ch[1].integrator_ma = 2323;
  fb.ch[1].outer_trim_rps_x100 = -3434;
  fb.ch[1].phase_err_cdeg = 4545;
  fb.ch[1].as5600_raw = 1111;
  fb.ch[1].flux_permille = 999;
  fb.ch[1].disturb_d_mv = 888;
  fb.ch[1].theta_flux_cdeg = 23456;
  fb.ch[1].state = 4;
  fb.ch[1].flags = 0x5A;
  fb.ch[1].resync_count = 17;
  fb.ch[1].fault_reason = 6;
  fb.uptime_ms = 123456789;
  fb.loop_foc_hz_x10 = 65001;
  fb.rx_crc_err = 12;
  fb.tx_drop = 34;
  fb.guard_tripped = 1;
  fb.fault_code = 5;
  fb.as5600_stats[0] = 1;
  fb.as5600_stats[1] = 2;
  fb.as5600_stats[2] = 3;
  fb.as5600_stats[3] = 4;
  fb.as5600_stats[4] = 5;
  fb.as5600_stats[5] = 6;
  return fb;
}

void ExpectDualStateChannelEqual(const sl_proto::DualStateM0& a, const sl_proto::DualStateM0& b) {
  EXPECT_EQ(a.wheel_mrad, b.wheel_mrad);
  EXPECT_EQ(a.vel_rps_x100, b.vel_rps_x100);
  EXPECT_EQ(a.iq_ma, b.iq_ma);
  EXPECT_EQ(a.id_ma, b.id_ma);
  EXPECT_EQ(a.st_flags, b.st_flags);
}

void ExpectDualStateEqual(const sl_proto::DualStateFeedback& a,
                          const sl_proto::DualStateFeedback& b) {
  ExpectDualStateChannelEqual(a.m0, b.m0);
  ExpectDualStateChannelEqual(a.m1, b.m1);
  EXPECT_EQ(a.vin_mv, b.vin_mv);
  EXPECT_EQ(a.ibus_ma, b.ibus_ma);
  EXPECT_EQ(a.thermal_pct, b.thermal_pct);
  EXPECT_EQ(a.fault_code, b.fault_code);
  EXPECT_EQ(a.rx_crc_err, b.rx_crc_err);
}

void ExpectDebugChannelEqual(const sl_proto::DebugChannel& a, const sl_proto::DebugChannel& b) {
  EXPECT_EQ(a.vel_cmd_rps_x100, b.vel_cmd_rps_x100);
  EXPECT_EQ(a.vel_obs_rps_x100, b.vel_obs_rps_x100);
  EXPECT_EQ(a.vq_mv, b.vq_mv);
  EXPECT_EQ(a.vd_mv, b.vd_mv);
  EXPECT_EQ(a.iq_cmd_ma, b.iq_cmd_ma);
  EXPECT_EQ(a.id_cmd_ma, b.id_cmd_ma);
  EXPECT_EQ(a.iq_ma, b.iq_ma);
  EXPECT_EQ(a.id_ma, b.id_ma);
  EXPECT_EQ(a.ilim_ma, b.ilim_ma);
  EXPECT_EQ(a.peak_ma, b.peak_ma);
  EXPECT_EQ(a.integrator_ma, b.integrator_ma);
  EXPECT_EQ(a.outer_trim_rps_x100, b.outer_trim_rps_x100);
  EXPECT_EQ(a.phase_err_cdeg, b.phase_err_cdeg);
  EXPECT_EQ(a.as5600_raw, b.as5600_raw);
  EXPECT_EQ(a.flux_permille, b.flux_permille);
  EXPECT_EQ(a.disturb_d_mv, b.disturb_d_mv);
  EXPECT_EQ(a.theta_flux_cdeg, b.theta_flux_cdeg);
  EXPECT_EQ(a.state, b.state);
  EXPECT_EQ(a.flags, b.flags);
  EXPECT_EQ(a.resync_count, b.resync_count);
  EXPECT_EQ(a.fault_reason, b.fault_reason);
}

void ExpectDebugEqual(const sl_proto::DebugStateFeedback& a, const sl_proto::DebugStateFeedback& b) {
  ExpectDebugChannelEqual(a.ch[0], b.ch[0]);
  ExpectDebugChannelEqual(a.ch[1], b.ch[1]);
  EXPECT_EQ(a.uptime_ms, b.uptime_ms);
  EXPECT_EQ(a.loop_foc_hz_x10, b.loop_foc_hz_x10);
  EXPECT_EQ(a.rx_crc_err, b.rx_crc_err);
  EXPECT_EQ(a.tx_drop, b.tx_drop);
  EXPECT_EQ(a.guard_tripped, b.guard_tripped);
  EXPECT_EQ(a.fault_code, b.fault_code);
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_EQ(a.as5600_stats[i], b.as5600_stats[i]);
  }
}

std::string DualStateFrameBytes(const sl_proto::DualStateFeedback& fb, uint8_t seq) {
  uint8_t buf[sl_proto::kMaxFrameSize];
  const std::size_t n = sl_proto::EncodeDualState(buf, sizeof(buf), seq, fb);
  return std::string(reinterpret_cast<const char*>(buf), n);
}

std::string DebugFrameBytes(const sl_proto::DebugStateFeedback& fb, uint8_t seq) {
  uint8_t buf[sl_proto::FrameSize(sl_proto::kFbDebug)];
  const std::size_t n = sl_proto::EncodeDebugState(buf, sizeof(buf), seq, fb);
  return std::string(reinterpret_cast<const char*>(buf), n);
}

std::string FaultEventFrameBytes(const sl_proto::FaultEvent& ev, uint8_t seq) {
  uint8_t buf[sl_proto::kMaxFrameSize];
  const std::size_t n = sl_proto::EncodeFaultEvent(buf, sizeof(buf), seq, ev);
  return std::string(reinterpret_cast<const char*>(buf), n);
}

}  // namespace

TEST(FocBridgeCoreTest, TelemetryBoardStateCallbackFiresOnceWithAllFields) {
  auto boards = MakeBoardsForCallbacks();
  double now = 10.0;
  auto core = MakeBinaryCoreForCallbacks(boards, &now);
  const sl_proto::DualStateFeedback fb = SampleDualStateFeedback();
  int calls = 0;
  std::size_t got_board = 99;
  uint8_t got_seq = 0;
  sl_proto::DualStateFeedback got;
  FocTelemetryCallbacks cb;
  cb.on_board_state = [&](std::size_t board_idx, uint8_t seq,
                          const sl_proto::DualStateFeedback& feedback) {
    ++calls;
    got_board = board_idx;
    got_seq = seq;
    got = feedback;
  };
  core->SetTelemetryCallbacks(cb);
  boards[1]->rx_queue = DualStateFrameBytes(fb, 0xA5);
  ASSERT_TRUE(core->PollRx(1, 0));
  EXPECT_EQ(calls, 1);
  EXPECT_EQ(got_board, 1u);
  EXPECT_EQ(got_seq, 0xA5);
  ExpectDualStateEqual(got, fb);
}

TEST(FocBridgeCoreTest, TelemetryDebugCallbackFiresOnceWithAllFieldsAndNoEstop) {
  auto boards = MakeBoardsForCallbacks();
  double now = 10.0;
  auto core = MakeBinaryCoreForCallbacks(boards, &now);
  ASSERT_TRUE(core->ArmAll());
  for (const auto& b : boards) {
    b->tx_log.clear();
  }
  const sl_proto::DebugStateFeedback fb = SampleDebugFeedback();
  int debug_calls = 0;
  int board_calls = 0;
  int fault_calls = 0;
  int command_calls = 0;
  std::size_t got_board = 99;
  uint8_t got_seq = 0;
  sl_proto::DebugStateFeedback got;
  FocTelemetryCallbacks cb;
  cb.on_board_state = [&](std::size_t, uint8_t, const sl_proto::DualStateFeedback&) { ++board_calls; };
  cb.on_debug = [&](std::size_t board_idx, uint8_t seq, const sl_proto::DebugStateFeedback& feedback) {
    ++debug_calls;
    got_board = board_idx;
    got_seq = seq;
    got = feedback;
  };
  cb.on_fault = [&](std::size_t, uint8_t, const sl_proto::FaultEvent&) { ++fault_calls; };
  cb.on_command = [&](std::size_t, uint8_t, const sl_proto::DualVelCommand&) { ++command_calls; };
  core->SetTelemetryCallbacks(cb);
  boards[2]->rx_queue = DebugFrameBytes(fb, 0xBE);
  ASSERT_TRUE(core->PollRx(2, 0));
  EXPECT_EQ(debug_calls, 1);
  EXPECT_EQ(board_calls, 0);
  EXPECT_EQ(fault_calls, 0);
  EXPECT_EQ(command_calls, 0);
  EXPECT_EQ(got_board, 2u);
  EXPECT_EQ(got_seq, 0xBE);
  ExpectDebugEqual(got, fb);
  EXPECT_TRUE(core->is_armed());
  EXPECT_FALSE(core->is_faulted());
  for (const auto& b : boards) {
    EXPECT_TRUE(b->tx_log.empty());
  }
}

TEST(FocBridgeCoreTest, TelemetryFaultCallbackOnceAndEstopBehaviorUnchanged) {
  sl_proto::FaultEvent ev;
  ev.ch = 1;
  ev.fault_code = sl_proto::kFaultOverCurrent;
  ev.peak_ma = 4321;
  ev.vin_mv = 11000;
  ev.uptime_ms = 99999;
  const std::string bytes = FaultEventFrameBytes(ev, 77);

  auto boards_no_cb = MakeBoardsForCallbacks();
  double now_no_cb = 10.0;
  auto core_no_cb = MakeBinaryCoreForCallbacks(boards_no_cb, &now_no_cb);
  ASSERT_TRUE(core_no_cb->ArmAll());
  for (const auto& b : boards_no_cb) {
    b->tx_log.clear();
  }
  boards_no_cb[1]->rx_queue = bytes;
  std::string fault_no_cb;
  ASSERT_TRUE(core_no_cb->PollRx(1, 0, &fault_no_cb));

  auto boards = MakeBoardsForCallbacks();
  double now = 10.0;
  auto core = MakeBinaryCoreForCallbacks(boards, &now);
  ASSERT_TRUE(core->ArmAll());
  for (const auto& b : boards) {
    b->tx_log.clear();
  }
  int fault_calls = 0;
  int board_calls = 0;
  int debug_calls = 0;
  std::size_t got_board = 99;
  uint8_t got_seq = 0;
  sl_proto::FaultEvent got;
  FocTelemetryCallbacks cb;
  cb.on_board_state = [&](std::size_t, uint8_t, const sl_proto::DualStateFeedback&) { ++board_calls; };
  cb.on_debug = [&](std::size_t, uint8_t, const sl_proto::DebugStateFeedback&) { ++debug_calls; };
  cb.on_fault = [&](std::size_t board_idx, uint8_t seq, const sl_proto::FaultEvent& event) {
    ++fault_calls;
    got_board = board_idx;
    got_seq = seq;
    got = event;
  };
  core->SetTelemetryCallbacks(cb);
  boards[1]->rx_queue = bytes;
  std::string fault_msg;
  ASSERT_TRUE(core->PollRx(1, 0, &fault_msg));
  EXPECT_EQ(fault_calls, 1);
  EXPECT_EQ(board_calls, 0);
  EXPECT_EQ(debug_calls, 0);
  EXPECT_EQ(got_board, 1u);
  EXPECT_EQ(got_seq, 77);
  EXPECT_EQ(got.ch, ev.ch);
  EXPECT_EQ(got.fault_code, ev.fault_code);
  EXPECT_EQ(got.peak_ma, ev.peak_ma);
  EXPECT_EQ(got.vin_mv, ev.vin_mv);
  EXPECT_EQ(got.uptime_ms, ev.uptime_ms);
  EXPECT_EQ(fault_msg, fault_no_cb);
  EXPECT_EQ(core->is_armed(), core_no_cb->is_armed());
  EXPECT_EQ(core->is_faulted(), core_no_cb->is_faulted());
  EXPECT_FALSE(core->is_armed());
  EXPECT_TRUE(core->is_faulted());
  for (std::size_t i = 0; i < boards.size(); ++i) {
    EXPECT_EQ(boards[i]->tx_log, boards_no_cb[i]->tx_log);
  }
}

TEST(FocBridgeCoreTest, TelemetryCommandCallbackFromStepControlMatchesSentFrame) {
  auto boards = MakeBoardsForCallbacks();
  double now = 10.0;
  auto core = MakeBinaryCoreForCallbacks(boards, &now);
  ASSERT_TRUE(core->ArmAll());
  for (const auto& b : boards) {
    b->tx_log.clear();
  }
  struct CapturedCommand {
    int calls = 0;
    uint8_t seq = 0;
    sl_proto::DualVelCommand cmd;
  };
  std::array<CapturedCommand, 3> captured{};
  FocTelemetryCallbacks cb;
  cb.on_command = [&](std::size_t board_idx, uint8_t seq, const sl_proto::DualVelCommand& cmd) {
    if (board_idx >= captured.size()) {
      return;
    }
    captured[board_idx].calls += 1;
    captured[board_idx].seq = seq;
    captured[board_idx].cmd = cmd;
  };
  core->SetTelemetryCallbacks(cb);
  core->OnCmdVel(0.20, 0.0);
  core->StepControl(now + 0.05);
  for (std::size_t i = 0; i < boards.size(); ++i) {
    EXPECT_EQ(captured[i].calls, 1);
    const auto frames = DecodeAllSlFrames(boards[i]->tx_log);
    ASSERT_EQ(frames.size(), 1u);
    ASSERT_EQ(frames[0].type, sl_proto::kCmdDualVel);
    sl_proto::DualVelCommand sent;
    ASSERT_TRUE(sl_proto::DecodeDualVel(frames[0], &sent));
    EXPECT_EQ(captured[i].seq, frames[0].seq);
    EXPECT_EQ(captured[i].cmd.m0_rps_x100, sent.m0_rps_x100);
    EXPECT_EQ(captured[i].cmd.m1_rps_x100, sent.m1_rps_x100);
    EXPECT_EQ(captured[i].cmd.flags, sent.flags);
    EXPECT_GT(sent.m0_rps_x100, 0);
    EXPECT_GT(sent.m1_rps_x100, 0);
  }
}

TEST(FocBridgeCoreTest, TelemetryCommandCallbackNotFiredWhenWriteThrows) {
  auto boards = MakeBoardsForCallbacks();
  double now = 10.0;
  auto core = MakeBinaryCoreForCallbacks(boards, &now);
  ASSERT_TRUE(core->ArmAll());
  for (const auto& b : boards) {
    b->tx_log.clear();
  }
  int calls = 0;
  FocTelemetryCallbacks cb;
  cb.on_command = [&](std::size_t, uint8_t, const sl_proto::DualVelCommand&) { ++calls; };
  core->SetTelemetryCallbacks(cb);
  boards[0]->throw_on_write = true;
  core->OnCmdVel(0.20, 0.0);
  EXPECT_NO_THROW(core->StepControl(now + 0.05));
  EXPECT_EQ(calls, 0);
  EXPECT_TRUE(core->is_faulted());
}

TEST(FocBridgeCoreTest, TelemetryCommandCallbackFromArmAllIdleFrame) {
  auto boards = MakeBoardsForCallbacks();
  double now = 10.0;
  auto core = MakeBinaryCoreForCallbacks(boards, &now);
  struct CapturedCommand {
    int calls = 0;
    uint8_t seq = 0;
    sl_proto::DualVelCommand cmd;
  };
  std::array<CapturedCommand, 3> captured{};
  FocTelemetryCallbacks cb;
  cb.on_command = [&](std::size_t board_idx, uint8_t seq, const sl_proto::DualVelCommand& cmd) {
    if (board_idx >= captured.size()) {
      return;
    }
    captured[board_idx].calls += 1;
    captured[board_idx].seq = seq;
    captured[board_idx].cmd = cmd;
  };
  core->SetTelemetryCallbacks(cb);
  ASSERT_TRUE(core->ArmAll());
  for (std::size_t i = 0; i < boards.size(); ++i) {
    EXPECT_EQ(captured[i].calls, 1);
    EXPECT_EQ(captured[i].cmd.m0_rps_x100, 0);
    EXPECT_EQ(captured[i].cmd.m1_rps_x100, 0);
    EXPECT_EQ(captured[i].cmd.flags, 0);
    const auto frames = DecodeAllSlFrames(boards[i]->tx_log);
    bool found_idle = false;
    for (const auto& frame : frames) {
      if (frame.type != sl_proto::kCmdDualVel) {
        continue;
      }
      found_idle = true;
      sl_proto::DualVelCommand sent;
      ASSERT_TRUE(sl_proto::DecodeDualVel(frame, &sent));
      EXPECT_EQ(captured[i].seq, frame.seq);
      EXPECT_EQ(captured[i].cmd.m0_rps_x100, sent.m0_rps_x100);
      EXPECT_EQ(captured[i].cmd.m1_rps_x100, sent.m1_rps_x100);
      EXPECT_EQ(captured[i].cmd.flags, sent.flags);
    }
    EXPECT_TRUE(found_idle);
  }
}

TEST(FocBridgeCoreTest, TelemetryThrowingCallbacksAreSwallowedAndStateUnchanged) {
  sl_proto::DualStateFeedback fb1 = SampleDualStateFeedback();
  fb1.m0.vel_rps_x100 = 100;
  fb1.m1.vel_rps_x100 = 100;
  sl_proto::DualStateFeedback fb2 = SampleDualStateFeedback();
  fb2.m0.vel_rps_x100 = -250;
  fb2.m1.vel_rps_x100 = -250;
  const std::string stream = DualStateFrameBytes(fb1, 31) +
                             DebugFrameBytes(SampleDebugFeedback(), 32) +
                             DualStateFrameBytes(fb2, 33);

  auto boards_ref = MakeBoardsForCallbacks();
  double now_ref = 10.0;
  auto core_ref = MakeBinaryCoreForCallbacks(boards_ref, &now_ref);
  boards_ref[0]->rx_queue = stream;
  ASSERT_TRUE(core_ref->PollRx(0, 0));

  auto boards = MakeBoardsForCallbacks();
  double now = 10.0;
  auto core = MakeBinaryCoreForCallbacks(boards, &now);
  int board_calls = 0;
  int debug_calls = 0;
  FocTelemetryCallbacks cb;
  cb.on_board_state = [&](std::size_t, uint8_t, const sl_proto::DualStateFeedback&) {
    ++board_calls;
    throw std::runtime_error("board state callback boom");
  };
  cb.on_debug = [&](std::size_t, uint8_t, const sl_proto::DebugStateFeedback&) { ++debug_calls; };
  core->SetTelemetryCallbacks(cb);
  boards[0]->rx_queue = stream;
  std::string fault_msg;
  bool poll_ok = false;
  EXPECT_NO_THROW({ poll_ok = core->PollRx(0, 0, &fault_msg); });
  EXPECT_TRUE(poll_ok);
  EXPECT_TRUE(fault_msg.empty());
  EXPECT_EQ(board_calls, 2);
  EXPECT_EQ(debug_calls, 1);
  EXPECT_EQ(core->measured_wheel_rad_s(), core_ref->measured_wheel_rad_s());
  EXPECT_EQ(core->is_faulted(), core_ref->is_faulted());

  auto boards_ref2 = MakeBoardsForCallbacks();
  double now_ref2 = 10.0;
  auto core_ref2 = MakeBinaryCoreForCallbacks(boards_ref2, &now_ref2);
  ASSERT_TRUE(core_ref2->ArmAll());
  for (const auto& b : boards_ref2) {
    b->tx_log.clear();
  }
  core_ref2->OnCmdVel(0.20, 0.0);
  core_ref2->StepControl(now_ref2 + 0.05);

  auto boards2 = MakeBoardsForCallbacks();
  double now2 = 10.0;
  auto core2 = MakeBinaryCoreForCallbacks(boards2, &now2);
  ASSERT_TRUE(core2->ArmAll());
  for (const auto& b : boards2) {
    b->tx_log.clear();
  }
  int command_calls = 0;
  FocTelemetryCallbacks cb2;
  cb2.on_command = [&](std::size_t, uint8_t, const sl_proto::DualVelCommand&) {
    ++command_calls;
    throw std::runtime_error("command callback boom");
  };
  core2->SetTelemetryCallbacks(cb2);
  core2->OnCmdVel(0.20, 0.0);
  EXPECT_NO_THROW(core2->StepControl(now2 + 0.05));
  EXPECT_EQ(command_calls, 3);
  EXPECT_EQ(core2->is_faulted(), core_ref2->is_faulted());
  for (std::size_t i = 0; i < boards2.size(); ++i) {
    EXPECT_EQ(boards2[i]->tx_log, boards_ref2[i]->tx_log);
  }
}

TEST(FocBridgeCoreTest, TelemetryCallbacksRunOutsideMutexesAndMayCallGetters) {
  auto boards = MakeBoardsForCallbacks();
  double now = 10.0;
  auto core = MakeBinaryCoreForCallbacks(boards, &now);
  int board_calls = 0;
  int debug_calls = 0;
  int fault_calls = 0;
  int command_calls = 0;
  auto exercise_getters = [&]() {
    (void)core->is_armed();
    (void)core->is_faulted();
    (void)core->has_fresh_wheel_feedback(now);
    (void)core->target_motor_rps();
    (void)core->measured_wheel_rad_s();
    (void)core->last_sync_scale();
  };
  FocTelemetryCallbacks cb;
  cb.on_board_state = [&](std::size_t, uint8_t, const sl_proto::DualStateFeedback&) {
    ++board_calls;
    exercise_getters();
  };
  cb.on_debug = [&](std::size_t, uint8_t, const sl_proto::DebugStateFeedback&) {
    ++debug_calls;
    exercise_getters();
  };
  cb.on_fault = [&](std::size_t, uint8_t, const sl_proto::FaultEvent&) {
    ++fault_calls;
    exercise_getters();
  };
  cb.on_command = [&](std::size_t, uint8_t, const sl_proto::DualVelCommand&) {
    ++command_calls;
    exercise_getters();
  };
  core->SetTelemetryCallbacks(cb);

  ASSERT_TRUE(core->ArmAll());
  EXPECT_EQ(command_calls, 3);
  core->OnCmdVel(0.20, 0.0);
  core->StepControl(now + 0.05);
  EXPECT_EQ(command_calls, 6);

  boards[0]->rx_queue = DualStateFrameBytes(SampleDualStateFeedback(), 11);
  ASSERT_TRUE(core->PollRx(0, 0));
  EXPECT_EQ(board_calls, 1);

  boards[0]->rx_queue = DebugFrameBytes(SampleDebugFeedback(), 12);
  ASSERT_TRUE(core->PollRx(0, 0));
  EXPECT_EQ(debug_calls, 1);

  sl_proto::FaultEvent ev;
  ev.ch = 0;
  ev.fault_code = sl_proto::kFaultSensor;
  boards[0]->rx_queue = FaultEventFrameBytes(ev, 13);
  ASSERT_TRUE(core->PollRx(0, 0));
  EXPECT_EQ(fault_calls, 1);
  EXPECT_TRUE(core->is_faulted());
}

TEST(FocBridgeCoreTest, TelemetryUnknownTypeIdAndBadCrcDebugFireNoCallbacks) {
  auto boards = MakeBoardsForCallbacks();
  double now = 10.0;
  auto core = MakeBinaryCoreForCallbacks(boards, &now);
  int board_calls = 0;
  int debug_calls = 0;
  int fault_calls = 0;
  int command_calls = 0;
  FocTelemetryCallbacks cb;
  cb.on_board_state = [&](std::size_t, uint8_t, const sl_proto::DualStateFeedback&) { ++board_calls; };
  cb.on_debug = [&](std::size_t, uint8_t, const sl_proto::DebugStateFeedback&) { ++debug_calls; };
  cb.on_fault = [&](std::size_t, uint8_t, const sl_proto::FaultEvent&) { ++fault_calls; };
  cb.on_command = [&](std::size_t, uint8_t, const sl_proto::DualVelCommand&) { ++command_calls; };
  core->SetTelemetryCallbacks(cb);

  const uint8_t unknown_frame[] = {0xAA, 0x55, 0x7F, 0x01, 0x00, 0x00};
  boards[0]->rx_queue.append(reinterpret_cast<const char*>(unknown_frame), sizeof(unknown_frame));
  ASSERT_TRUE(core->PollRx(0, 0));
  EXPECT_EQ(board_calls, 0);
  EXPECT_EQ(debug_calls, 0);
  EXPECT_EQ(fault_calls, 0);
  EXPECT_EQ(command_calls, 0);

  uint8_t bad_crc[sl_proto::FrameSize(sl_proto::kFbDebug)];
  const std::size_t n = sl_proto::EncodeDebugState(bad_crc, sizeof(bad_crc), 21, SampleDebugFeedback());
  ASSERT_EQ(n, sizeof(bad_crc));
  bad_crc[n - 1] ^= 0xFF;
  boards[0]->rx_queue.append(reinterpret_cast<const char*>(bad_crc), n);
  ASSERT_TRUE(core->PollRx(0, 0));
  EXPECT_EQ(board_calls, 0);
  EXPECT_EQ(debug_calls, 0);
  EXPECT_EQ(fault_calls, 0);
  EXPECT_EQ(command_calls, 0);
  EXPECT_FALSE(core->is_faulted());

  boards[0]->rx_queue = DebugFrameBytes(SampleDebugFeedback(), 22);
  ASSERT_TRUE(core->PollRx(0, 0));
  EXPECT_EQ(debug_calls, 1);
}

TEST(FocBridgeCoreTest, TelemetryExplicitEmptyCallbacksMatchDefaultBehavior) {
  auto boards_default = MakeBoardsForCallbacks();
  double now_default = 10.0;
  auto core_default = MakeBinaryCoreForCallbacks(boards_default, &now_default);
  ASSERT_TRUE(core_default->ArmAll());
  core_default->OnCmdVel(0.20, 0.0);
  core_default->StepControl(now_default + 0.05);

  auto boards = MakeBoardsForCallbacks();
  double now = 10.0;
  auto core = MakeBinaryCoreForCallbacks(boards, &now);
  core->SetTelemetryCallbacks(FocTelemetryCallbacks{});
  ASSERT_TRUE(core->ArmAll());
  core->OnCmdVel(0.20, 0.0);
  core->StepControl(now + 0.05);

  EXPECT_EQ(core->is_armed(), core_default->is_armed());
  for (std::size_t i = 0; i < boards.size(); ++i) {
    EXPECT_EQ(boards[i]->tx_log, boards_default[i]->tx_log);
  }
}

}  // namespace
}  // namespace umeonigiri_serial_bridge
