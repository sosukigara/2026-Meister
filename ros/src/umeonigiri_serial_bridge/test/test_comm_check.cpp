#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "fake_esp32.hpp"
#include "umeonigiri_serial_bridge/comm_check.hpp"
#include "umeonigiri_serial_bridge/feedback_hz_measure.hpp"
#include "umeonigiri_serial_bridge/stream_parser.hpp"

namespace msb = umeonigiri_serial_bridge;
namespace proto = meister::proto;

namespace {

msb::SerialOpener Opener(msb::test::FakeEsp32* esp) {
  return [esp](const std::string&, int) -> std::shared_ptr<msb::SerialIo> {
    return msb::test::NonOwning(esp);
  };
}

}  // namespace

TEST(CommCheck, PassesWhenEsp32AnswersBothDirections) {
  msb::test::FakeEsp32 esp;
  const auto result = msb::RunCommCheck("fake", msb::kDefaultBaud, 0.2, false, Opener(&esp));

  ASSERT_EQ(result.steps.size(), 3u);
  EXPECT_EQ(result.steps[0].name, "uplink");
  EXPECT_EQ(result.steps[1].name, "downlink");
  EXPECT_EQ(result.steps[2].name, "err_flag");
}

TEST(CommCheck, FailsWhenEsp32NeverAnswers) {
  msb::test::FakeEsp32Options opts;
  opts.reply = false;
  msb::test::FakeEsp32 esp(opts);
  EXPECT_THROW(msb::RunCommCheck("fake", msb::kDefaultBaud, 0.2, false, Opener(&esp)),
               msb::CommError);
}

TEST(CommCheck, FailsWhenValidCommandIsFlaggedAsError) {
  msb::test::FakeEsp32Options opts;
  opts.reject_valid = true;
  msb::test::FakeEsp32 esp(opts);
  EXPECT_THROW(msb::RunCommCheck("fake", msb::kDefaultBaud, 0.2, false, Opener(&esp)),
               msb::CommError);
}

TEST(CommCheck, FailsWhenCorruptFrameIsNotAcknowledged) {
  msb::test::FakeEsp32Options opts;
  opts.notice_corrupt = false;
  msb::test::FakeEsp32 esp(opts);
  EXPECT_THROW(msb::RunCommCheck("fake", msb::kDefaultBaud, 0.2, false, Opener(&esp)),
               msb::CommError);
}

TEST(CommCheck, SendsOnlyNeutralCommands) {
  msb::test::FakeEsp32 esp;
  msb::RunCommCheck("fake", msb::kDefaultBaud, 0.2, false, Opener(&esp));

  msb::StreamFrameParser parser;
  std::vector<proto::Frame> frames;
  parser.Feed(esp.written().data(), esp.written().size(), &frames);
  ASSERT_EQ(frames.size(), 4u);
  EXPECT_EQ(frames[0].type, proto::kCmdMotorVelocity);
  EXPECT_EQ(frames[1].type, proto::kCmdSteeringAngle);
  EXPECT_EQ(frames[2].type, proto::kCmdArmAngle);
  EXPECT_EQ(frames[3].type, proto::kCmdGripper);
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t ch = 0; ch * 2 < frames[i].payloadSize; ++ch) {
      EXPECT_EQ(proto::FrameGetInt16(frames[i], ch * 2), 0);
    }
  }
  EXPECT_EQ(proto::FrameGetU8(frames[3], 0), proto::kGripperStop);
}

TEST(CommCheck, ReleasesDtrBeforeAnyIo) {
  msb::test::FakeEsp32 ok;
  EXPECT_NO_THROW(msb::RunCommCheck("fake", msb::kDefaultBaud, 0.2, false, Opener(&ok)));

  msb::test::FakeEsp32Options opts;
  opts.dtr_stuck = true;
  msb::test::FakeEsp32 stuck(opts);
  EXPECT_THROW(msb::RunCommCheck("fake", msb::kDefaultBaud, 0.2, false, Opener(&stuck)),
               msb::CommError);
}

TEST(CommCheck, NeutralFramesAreAllZero) {
  const auto frames = msb::NeutralCommandFrames();
  ASSERT_EQ(frames.size(), 4u);
  EXPECT_EQ(frames[0].size(), proto::FrameSize(proto::kCmdMotorVelocity));
  EXPECT_EQ(frames[1].size(), proto::FrameSize(proto::kCmdSteeringAngle));
  EXPECT_EQ(frames[2].size(), proto::FrameSize(proto::kCmdArmAngle));
  EXPECT_EQ(frames[3].size(), proto::FrameSize(proto::kCmdGripper));
  for (const auto& frame : frames) {
    EXPECT_EQ(proto::CheckChecksum(frame.data(), frame.size()), true);
  }
  EXPECT_EQ(frames[3][2], proto::kGripperStop);
}

TEST(CommCheck, ResetsAgainAfterErrFlagStepWhenResetEnabled) {
  msb::test::FakeEsp32 esp;
  const auto result = msb::RunCommCheck("fake", msb::kDefaultBaud, 0.2, /*reset=*/true,
                                        Opener(&esp));
  EXPECT_EQ(result.steps.size(), 3u);
  EXPECT_EQ(esp.rts_high_count(), 2);
}

TEST(CommCheck, ReportsResidualErrorFlagWhenResetDisabled) {
  msb::test::FakeEsp32 esp;
  const auto result = msb::RunCommCheck("fake", msb::kDefaultBaud, 0.2, /*reset=*/false,
                                        Opener(&esp));
  EXPECT_EQ(result.steps.size(), 3u);
  EXPECT_NE(result.note.find("error_flags"), std::string::npos);
  EXPECT_NE(result.note.find("--reset"), std::string::npos);
}

TEST(CommCheck, ClearsProtocolErrorFlagAfterFinalReset) {
  msb::test::FakeEsp32 esp;
  const auto result = msb::RunCommCheck("fake", msb::kDefaultBaud, 0.2, /*reset=*/true,
                                        Opener(&esp));
  ASSERT_EQ(result.steps.size(), 3u);
  EXPECT_EQ(esp.error_flags(), 0);

  const auto m = msb::MeasureFeedbackHz("fake", msb::kDefaultBaud, 0.15,
                                        /*with_commands=*/false, /*reset=*/false,
                                        Opener(&esp));
  EXPECT_EQ(m.protocol_errors, 0);
}

TEST(CommCheck, SkipArmOmitsArmCommandFrame) {
  const auto frames = msb::NeutralCommandFrames(/*include_arm=*/false);
  ASSERT_EQ(frames.size(), 3u);
  EXPECT_EQ(frames[0][1], static_cast<uint8_t>(proto::kCmdMotorVelocity));
  EXPECT_EQ(frames[1][1], static_cast<uint8_t>(proto::kCmdSteeringAngle));
  EXPECT_EQ(frames[2][1], static_cast<uint8_t>(proto::kCmdGripper));

  msb::test::FakeEsp32 esp;
  const auto result = msb::RunCommCheck("fake", msb::kDefaultBaud, 0.2, /*reset=*/false,
                                        Opener(&esp), /*include_arm=*/false);
  ASSERT_EQ(result.steps.size(), 3u);

  msb::StreamFrameParser parser;
  std::vector<proto::Frame> written;
  parser.Feed(esp.written().data(), esp.written().size(), &written);
  ASSERT_EQ(written.size(), 3u);
  for (const auto& f : written) {
    EXPECT_NE(f.type, proto::kCmdArmAngle);
  }
}
