#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "fake_esp32.hpp"
#include "umeonigiri_serial_bridge/uptime.hpp"
#include "umeonigiri_serial_bridge/estop_clear_sync.hpp"
#include "umeonigiri_serial_bridge/bridge_core.hpp"
#include "umeonigiri_serial_bridge/comm_check.hpp"
#include "umeonigiri_serial_bridge/stream_parser.hpp"

namespace msb = umeonigiri_serial_bridge;
namespace proto = meister::proto;

namespace {

class FakeClock {
 public:
  double now() const { return now_s_; }
  void Advance(double seconds) { now_s_ += seconds; }

 private:
  double now_s_ = 1000.0;
};

struct Harness {
  // Matches LibSerialIo open behavior (DTR deasserted).
  msb::test::FakeEsp32 esp{MakeEspOptions()};
  FakeClock clock;
  std::unique_ptr<msb::BridgeCore> core;

  static msb::test::FakeEsp32Options MakeEspOptions() {
    msb::test::FakeEsp32Options opts;
    opts.dtr_asserted_at_open = false;
    return opts;
  }

  Harness() {
    msb::BridgeParams params;
    params.serial_port = "fake";
    params.baud = msb::kDefaultBaud;
    params.kinematics.wheelbase_m = 0.3;
    params.kinematics.max_linear_vel_mps = 1.0;
    params.kinematics.max_steering_deg = 30.0;
    params.cmd_timeout_s = 0.5;
    auto* esp_ptr = &esp;
    core = std::make_unique<msb::BridgeCore>(
        params,
        [esp_ptr](const std::string&, int) -> std::shared_ptr<msb::SerialIo> {
          return msb::test::NonOwning(esp_ptr);
        },
        [this] { return clock.now(); });
  }

  std::vector<proto::TypeId> WrittenTypes() {
    msb::StreamFrameParser parser;
    std::vector<proto::Frame> frames;
    parser.Feed(esp.written().data(), esp.written().size(), &frames);
    std::vector<proto::TypeId> out;
    for (const auto& f : frames) {
      out.push_back(f.type);
    }
    return out;
  }
};

class ThrowingSerialIo final : public msb::SerialIo {
 public:
  std::size_t Read(uint8_t*, std::size_t, int) override {
    throw std::runtime_error("read boom");
  }
  void Write(const uint8_t*, std::size_t) override { throw std::runtime_error("write boom"); }
  void Flush() override { throw std::runtime_error("flush boom"); }
  void ResetInputBuffer() override {}
  void SetDtr(bool) override {}
  void SetRts(bool) override {}
};

}  // namespace

TEST(BridgeCore, RunSerialOpDropsLinkAndReturnsError) {
  int opens = 0;
  FakeClock clock;
  msb::BridgeParams params;
  params.serial_port = "fake";
  params.baud = msb::kDefaultBaud;
  params.kinematics.wheelbase_m = 0.3;
  params.kinematics.max_linear_vel_mps = 1.0;
  params.kinematics.max_steering_deg = 30.0;
  params.cmd_timeout_s = 0.5;

  auto factory = [&](const std::string&, int) -> std::shared_ptr<msb::SerialIo> {
    ++opens;
    if (opens == 1) {
      return std::make_shared<ThrowingSerialIo>();
    }
    auto* esp = new msb::test::FakeEsp32();
    return std::shared_ptr<msb::SerialIo>(esp, [](msb::SerialIo* p) { delete p; });
  };

  msb::BridgeCore core(params, factory, [&clock] { return clock.now(); });
  const std::string error = msb::RunSerialOp(core, [&] { core.OnCmdVel(0.5, 0.0); });
  EXPECT_EQ(error, "write boom");

  clock.Advance(2.1);
  core.OnCmdVel(0.5, 0.0);
  EXPECT_EQ(opens, 2);
}

TEST(BridgeCore, CmdVelWritesSteeringFrameOnly) {
  Harness h;
  h.core->OnCmdVel(0.5, 0.0);
  EXPECT_EQ(h.WrittenTypes(),
            (std::vector<proto::TypeId>{proto::kCmdSteeringAngle}));

  msb::StreamFrameParser parser;
  std::vector<proto::Frame> frames;
  parser.Feed(h.esp.written().data(), h.esp.written().size(), &frames);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(proto::FrameGetInt16(frames[0], 0), 0);
}

TEST(BridgeCore, ArmMessageWritesOneArmFrame) {
  Harness h;
  ASSERT_TRUE(h.core->OnArmJoint({0, 600, 1200, 1800}));
  EXPECT_EQ(h.WrittenTypes(), (std::vector<proto::TypeId>{proto::kCmdArmAngle}));

  msb::StreamFrameParser parser;
  std::vector<proto::Frame> frames;
  parser.Feed(h.esp.written().data(), h.esp.written().size(), &frames);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(proto::FrameGetInt16(frames[0], 0), 0);
  EXPECT_EQ(proto::FrameGetInt16(frames[0], 2), 600);
  EXPECT_EQ(proto::FrameGetInt16(frames[0], 4), 1200);
  EXPECT_EQ(proto::FrameGetInt16(frames[0], 6), 1800);
  
}

TEST(BridgeCore, GripperMessageWritesOneGripperFrame) {
  Harness h;
  h.core->OnGripper(proto::kGripperOpen);
  EXPECT_EQ(h.WrittenTypes(), (std::vector<proto::TypeId>{proto::kCmdGripper}));
}

TEST(BridgeCore, OutOfRangeJointIsClampedNotWrapped) {
  Harness h;
  ASSERT_TRUE(h.core->OnArmJoint({-100, 600, 1200, 4000}));
  msb::StreamFrameParser parser;
  std::vector<proto::Frame> frames;
  parser.Feed(h.esp.written().data(), h.esp.written().size(), &frames);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(proto::FrameGetInt16(frames[0], 0), 0);
  EXPECT_EQ(proto::FrameGetInt16(frames[0], 6), 3600);
}

TEST(BridgeCore, ArmFeedbackFrameDecodesAngles) {
  Harness h;
  const int16_t raw[proto::kNumArmServos] = {1800, -1, 2831, 619};
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = proto::EncodeArmFeedback(buf, sizeof(buf), 0, raw);
  h.esp.InjectRx(buf, n);

  std::vector<msb::Feedback> states;
  std::vector<uint8_t> errors;
  std::vector<msb::ImuReport> imus;
  std::vector<msb::ArmFeedback> arm_fbs;
  ASSERT_TRUE(h.core->RxOnce(&states, &errors, 0, &imus, &arm_fbs));
  ASSERT_EQ(arm_fbs.size(), 1u);
  EXPECT_EQ(arm_fbs[0].angles_tenths[0], 1800);
  EXPECT_EQ(arm_fbs[0].angles_tenths[1], -1);
  EXPECT_EQ(arm_fbs[0].angles_tenths[2], 2831);
  EXPECT_EQ(arm_fbs[0].angles_tenths[3], 619);
}

TEST(BridgeCore, WrongJointCountIsIgnored) {
  Harness h;
  EXPECT_FALSE(h.core->OnArmJoint({0, 900, 1800}));
  EXPECT_FALSE(h.core->OnArmJoint({0, 600, 1200, 1800, 450}));
  EXPECT_TRUE(h.esp.written().empty());
}

TEST(BridgeCore, WatchdogStopsAfterTimeoutOnlyOnce) {
  Harness h;
  h.core->OnCmdVel(0.5, 0.0);

  h.clock.Advance(0.4);
  EXPECT_FALSE(h.core->OnWatchdog(h.clock.now()).send_stop);

  h.clock.Advance(0.2);
  EXPECT_TRUE(h.core->OnWatchdog(h.clock.now()).send_stop);

  const auto written_after_first_stop = h.esp.written().size();
  EXPECT_FALSE(h.core->OnWatchdog(h.clock.now()).send_stop);
  EXPECT_EQ(h.esp.written().size(), written_after_first_stop);
}

TEST(BridgeCore, CmdVelResetsWatchdog) {
  Harness h;
  h.core->OnCmdVel(0.5, 0.0);
  h.clock.Advance(0.4);
  h.core->OnCmdVel(0.5, 0.0);
  h.clock.Advance(0.4);
  EXPECT_FALSE(h.core->OnWatchdog(h.clock.now()).send_stop);
}

TEST(BridgeCore, ArmTimeoutHoldsLastTarget) {
  Harness h;
  h.core->OnCmdVel(0.5, 0.0);
  ASSERT_TRUE(h.core->OnArmJoint({0, 600, 1200, 1800}));
  const auto before = h.esp.written().size();

  // Keep cmd_vel fresh so only arm times out (avoids mixing stop frames).
  h.clock.Advance(0.6);
  h.core->OnCmdVel(0.5, 0.0);
  const auto after_cmd = h.esp.written().size();
  ASSERT_GT(after_cmd, before);
  const auto verdict = h.core->OnWatchdog(h.clock.now());
  EXPECT_TRUE(verdict.arm_idle_started);
  EXPECT_EQ(h.esp.written().size(), after_cmd);

  EXPECT_FALSE(h.core->OnWatchdog(h.clock.now()).arm_idle_started);
}

TEST(BridgeCore, ArmCommandClearsIdleWarning) {
  Harness h;
  h.clock.Advance(0.6);
  EXPECT_TRUE(h.core->OnWatchdog(h.clock.now()).arm_idle_started);

  ASSERT_TRUE(h.core->OnArmJoint({0, 600, 1200, 1800}));
  h.clock.Advance(0.6);
  EXPECT_TRUE(h.core->OnWatchdog(h.clock.now()).arm_idle_started);
}

TEST(BridgeCore, SendStopWritesNeutralSteering) {
  Harness h;
  h.core->SendStop();
  EXPECT_EQ(h.WrittenTypes(),
            (std::vector<proto::TypeId>{proto::kCmdSteeringAngle}));

  msb::StreamFrameParser parser;
  std::vector<proto::Frame> frames;
  parser.Feed(h.esp.written().data(), h.esp.written().size(), &frames);
  ASSERT_EQ(frames.size(), 1u);
  for (std::size_t ch = 0; ch * 2 < frames[0].payloadSize; ++ch) {
    EXPECT_EQ(proto::FrameGetInt16(frames[0], ch * 2), 0);
  }
}

TEST(BridgeCore, RxOnceDecodesStateFrames) {
  Harness h;
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = proto::EncodeState(buf, sizeof(buf), 0, 0x02, 0, 0, 0, 0, 0, 100u);
  h.esp.InjectRx(buf, n);

  std::vector<msb::Feedback> states;
  std::vector<uint8_t> errors;
  ASSERT_TRUE(h.core->RxOnce(&states, &errors, 0));
  ASSERT_EQ(states.size(), 1u);
  EXPECT_EQ(states[0].state, 0x02);
  EXPECT_EQ(states[0].uptime_ms, 100u);
  EXPECT_TRUE(errors.empty());
}

TEST(BridgeCore, RxOnceReportsErrorFrames) {
  Harness h;
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = proto::EncodeError(buf, sizeof(buf), 0, 0x07);
  h.esp.InjectRx(buf, n);

  std::vector<msb::Feedback> states;
  std::vector<uint8_t> errors;
  ASSERT_TRUE(h.core->RxOnce(&states, &errors, 0));
  EXPECT_TRUE(states.empty());
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0], 0x07);
}

TEST(BridgeCore, RxOnceDecodesImuFrames) {
  Harness h;
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = proto::EncodeImu(buf, sizeof(buf), 0, 1800, 0xC0);
  h.esp.InjectRx(buf, n);

  std::vector<msb::Feedback> states;
  std::vector<uint8_t> errors;
  std::vector<msb::ImuReport> imus;
  ASSERT_TRUE(h.core->RxOnce(&states, &errors, 0, &imus));
  EXPECT_TRUE(states.empty());
  EXPECT_TRUE(errors.empty());
  ASSERT_EQ(imus.size(), 1u);
  EXPECT_EQ(imus[0].yaw_tenths, 1800);
  EXPECT_EQ(imus[0].calib, 0xC0);
}

TEST(BridgeCore, RxOnceKeepsPartialFrameAcrossCalls) {
  Harness h;
  uint8_t frame[proto::kMaxFrameSize];
  const auto n = proto::EncodeState(frame, sizeof(frame), 0, 0, 0);

  h.esp.InjectRx(frame, 5);
  std::vector<msb::Feedback> states;
  std::vector<uint8_t> errors;
  ASSERT_TRUE(h.core->RxOnce(&states, &errors, 0));
  EXPECT_TRUE(states.empty());

  h.esp.InjectRx(frame + 5, n - 5);
  ASSERT_TRUE(h.core->RxOnce(&states, &errors, 0));
  ASSERT_EQ(states.size(), 1u);
  EXPECT_EQ(states[0].seq, 0);
}

TEST(BridgeCore, DropLinkQuarantinesBrokenLinkAndReopens) {
  int opens = 0;
  auto destroyed = std::make_shared<int>(0);
  std::vector<msb::test::FakeEsp32*> links;
  FakeClock clock;

  msb::BridgeParams params;
  params.serial_port = "fake";
  params.baud = msb::kDefaultBaud;
  params.kinematics.wheelbase_m = 0.3;
  params.kinematics.max_linear_vel_mps = 1.0;
  params.kinematics.max_steering_deg = 30.0;
  params.cmd_timeout_s = 0.5;

  auto factory = [&](const std::string&, int) -> std::shared_ptr<msb::SerialIo> {
    ++opens;
    msb::test::FakeEsp32Options opts;
    opts.dtr_asserted_at_open = false;
    auto* esp = new msb::test::FakeEsp32(opts);
    links.push_back(esp);
    // Capture shared counter by value; quarantine list outlives the test stack.
    return std::shared_ptr<msb::SerialIo>(
        esp, [destroyed](msb::SerialIo* p) {
          ++*destroyed;
          delete p;
        });
  };

  msb::BridgeCore core(params, factory, [&clock] { return clock.now(); });
  core.OnCmdVel(0.5, 0.0);
  ASSERT_EQ(opens, 1);

  core.DropLink();
  EXPECT_EQ(*destroyed, 1);

  clock.Advance(2.1);
  core.OnCmdVel(0.5, 0.0);
  EXPECT_EQ(opens, 2);
  EXPECT_EQ(*destroyed, 1);
  ASSERT_EQ(links.size(), 2u);
  EXPECT_FALSE(links[1]->written().empty());
}

TEST(BridgeCore, DropLinkClearsPartialRxBuffer) {
  int opens = 0;
  msb::test::FakeEsp32Options opts;
  opts.dtr_asserted_at_open = false;
  opts.reply = false;
  msb::test::FakeEsp32 esp1(opts);
  msb::test::FakeEsp32 esp2(opts);
  FakeClock clock;

  msb::BridgeParams params;
  params.serial_port = "fake";
  params.baud = msb::kDefaultBaud;
  msb::BridgeCore core(
      params,
      [&](const std::string&, int) -> std::shared_ptr<msb::SerialIo> {
        return (++opens == 1) ? msb::test::NonOwning(&esp1) : msb::test::NonOwning(&esp2);
      },
      [&] { return clock.now(); });

  uint8_t frame[proto::kMaxFrameSize];
  const auto n = proto::EncodeState(frame, sizeof(frame), 0, 0x01, 0);

  // Feed first 4 bytes before disconnect.
  esp1.InjectRx(frame, 4);
  std::vector<msb::Feedback> states;
  std::vector<uint8_t> errors;
  ASSERT_TRUE(core.RxOnce(&states, &errors, 0));
  EXPECT_TRUE(states.empty());

  core.DropLink();
  clock.Advance(2.1);

  // Reconnected link sends a fresh full frame; it must decode cleanly without partial prefix corruption.
  esp2.InjectRx(frame, n);
  ASSERT_TRUE(core.RxOnce(&states, &errors, 0));
  ASSERT_EQ(states.size(), 1u);
  EXPECT_EQ(states[0].state, 0x01);
}

TEST(BridgeCore, WatchdogRetriesStopAfterLinkBecomesAvailable) {
  bool link_available = false;
  msb::test::FakeEsp32Options opts;
  opts.dtr_asserted_at_open = false;
  msb::test::FakeEsp32 esp(opts);
  FakeClock clock;

  msb::BridgeParams params;
  params.serial_port = "fake";
  params.baud = msb::kDefaultBaud;
  params.cmd_timeout_s = 0.5;
  msb::BridgeCore core(
      params,
      [&](const std::string&, int) -> std::shared_ptr<msb::SerialIo> {
        return link_available ? msb::test::NonOwning(&esp) : nullptr;
      },
      [&] { return clock.now(); });

  clock.Advance(0.6);
  // Link is down: watchdog must NOT mark zero_sent_=true.
  EXPECT_FALSE(core.OnWatchdog(clock.now()).send_stop);

  link_available = true;
  clock.Advance(2.1);
  // Once link reconnects, watchdog sends stop frame.
  EXPECT_TRUE(core.OnWatchdog(clock.now()).send_stop);
  EXPECT_FALSE(esp.written().empty());
}

TEST(BridgeCore, DropLinkIfActiveIgnoresStaleLinkAfterReconnect) {
  int opens = 0;
  msb::test::FakeEsp32Options opts;
  opts.dtr_asserted_at_open = false;
  msb::test::FakeEsp32 esp1(opts);
  msb::test::FakeEsp32 esp2(opts);
  FakeClock clock;

  msb::BridgeParams params;
  params.serial_port = "fake";
  params.baud = msb::kDefaultBaud;
  msb::BridgeCore core(
      params,
      [&](const std::string&, int) -> std::shared_ptr<msb::SerialIo> {
        return (++opens == 1) ? msb::test::NonOwning(&esp1) : msb::test::NonOwning(&esp2);
      },
      [&] { return clock.now(); });

  const auto link1 = core.CurrentLink();
  ASSERT_NE(link1, nullptr);
  core.DropLink();
  clock.Advance(2.1);
  const auto link2 = core.CurrentLink();
  ASSERT_NE(link2, nullptr);
  ASSERT_NE(link1, link2);

  // Stale thread attempting to drop link1 must not disturb the newly reconnected link2.
  core.DropLinkIfActive(link1);
  EXPECT_EQ(core.CurrentLink(), link2);
  EXPECT_EQ(opens, 2);
}

TEST(BridgeCore, RxOnceHandlesNullOutputPointersSafely) {
  Harness h;
  uint8_t buf[proto::kMaxFrameSize];
  const auto n1 = proto::EncodeState(buf, sizeof(buf), 0, 0x01, 0);
  h.esp.InjectRx(buf, n1);
  const auto n2 = proto::EncodeError(buf, sizeof(buf), 0, 0x05);
  h.esp.InjectRx(buf, n2);
  const auto n3 = proto::EncodeImu(buf, sizeof(buf), 0, 900, 0xFF);
  h.esp.InjectRx(buf, n3);

  EXPECT_TRUE(h.core->RxOnce(nullptr, nullptr, 0, nullptr));
}

TEST(BridgeCore, WatchdogFailsSafeOnNonFiniteTimestamp) {
  Harness h;
  h.core->OnCmdVel(0.5, 0.0);
  const auto before = h.esp.written().size();
  const auto verdict = h.core->OnWatchdog(std::numeric_limits<double>::quiet_NaN());
  EXPECT_TRUE(verdict.send_stop);
  EXPECT_GT(h.esp.written().size(), before);
}
TEST(EstopClearSync, DefersOldStateUntilClearIsObservedOrTimesOut) {
  EXPECT_TRUE(msb::DeferEstopFeedback(40, 41, 10.1, 10.0));
  EXPECT_TRUE(msb::DeferEstopFeedback(40, 41, 9.99, 10.0));
  EXPECT_FALSE(msb::DeferEstopFeedback(41, 41, 10.1, 10.0));
  EXPECT_FALSE(msb::DeferEstopFeedback(40, 41, 11.0, 10.0));
}

TEST(EstopClearSync, HandlesSequenceWraparound) {
  EXPECT_FALSE(msb::DeferEstopFeedback(0, 255, 10.1, 10.0));
  EXPECT_TRUE(msb::DeferEstopFeedback(254, 255, 10.1, 10.0));
}

TEST(EstopClearSync, GateUsesDecodedFeedbackSequenceThroughClearAndRollback) {
  auto DecodeFeedback = [](uint8_t frame_seq, uint8_t estop_reason, uint8_t last_rx_seq) {
    uint8_t buf[proto::kMaxFrameSize];
    const auto n = proto::EncodeState(buf, sizeof(buf), frame_seq, 0x01, 0, estop_reason,
                                      last_rx_seq);
    msb::StreamFrameParser parser;
    std::vector<proto::Frame> frames;
    parser.Feed(buf, n, &frames);
    EXPECT_EQ(frames.size(), 1u);
    return frames.empty() ? msb::Feedback{} : msb::DecodeStateFrame(frames.front());
  };

  msb::EstopFeedbackGate gate;
  const auto active_old = DecodeFeedback(1, 1, 40);
  EXPECT_TRUE(gate.ShouldLatch(active_old.EstopActive(), active_old.last_rx_seq, 10.0));

  gate.RecordClearSent(41, 10.0);
  // Old 100 Hz kFbState still carries estopReason from before the clear took effect.
  EXPECT_FALSE(gate.ShouldLatch(active_old.EstopActive(), active_old.last_rx_seq, 10.02));

  const auto cleared = DecodeFeedback(2, 0, 41);
  EXPECT_FALSE(gate.ShouldLatch(cleared.EstopActive(), cleared.last_rx_seq, 10.03));

  // Board processed the clear sequence but remained in E-STOP (rollback).
  const auto rollback = DecodeFeedback(3, 1, 41);
  EXPECT_TRUE(gate.ShouldLatch(rollback.EstopActive(), rollback.last_rx_seq, 10.04));

  const auto active_new_seq = DecodeFeedback(4, 1, 42);
  EXPECT_TRUE(gate.ShouldLatch(active_new_seq.EstopActive(), active_new_seq.last_rx_seq, 10.05));

  // If feedback never observes the clear sequence, the suppression expires.
  EXPECT_TRUE(gate.ShouldLatch(active_old.EstopActive(), active_old.last_rx_seq, 11.01));
}

TEST(EstopClearSync, GateHandlesSequenceWrapAcrossClear) {
  msb::EstopFeedbackGate gate;
  gate.RecordClearSent(255, 20.0);
  EXPECT_FALSE(gate.ShouldLatch(true, 254, 20.01));
  EXPECT_TRUE(gate.ShouldLatch(true, 0, 20.02));
}

TEST(Uptime, MillisecondsWrapToProtocolWidth) {
  EXPECT_EQ(msb::MillisecondsToUptime(0xFFFFFFFFULL), 0xFFFFFFFFU);
  EXPECT_EQ(msb::MillisecondsToUptime(0x100000000ULL), 0U);
  EXPECT_EQ(msb::MillisecondsToUptime(0x100000005ULL), 5U);
}
