#include <gtest/gtest.h>

#include <vector>

#include "umeonigiri_serial_bridge/frames.hpp"
#include "umeonigiri_serial_bridge/serial_io.hpp"
#include "umeonigiri_serial_bridge/stream_parser.hpp"

namespace msb = umeonigiri_serial_bridge;
namespace proto = meister::proto;

namespace {

std::vector<uint8_t> SteeringFrame(std::initializer_list<int16_t> vals, uint8_t seq = 0) {
  msb::SteeringArray a{};
  std::size_t i = 0;
  for (int16_t v : vals) a[i++] = v;
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = msb::EncodeSteering(buf, sizeof(buf), seq, a);
  return {buf, buf + n};
}

std::vector<int16_t> ReadChannels(const proto::Frame& f, std::size_t count) {
  std::vector<int16_t> out;
  for (std::size_t i = 0; i < count; ++i) {
    out.push_back(proto::FrameGetInt16(f, i * sizeof(int16_t)));
  }
  return out;
}

}  // namespace

TEST(ProtocolV2, Crc8MaximKnownVector) {
  const uint8_t data[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(proto::Crc8Maxim(data, sizeof(data)), 0xA1);
}

TEST(Frames, HeaderCrcAndSequenceLayout) {
  msb::SteeringArray steer{900, -900, 2000, -2000};
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = msb::EncodeSteering(buf, sizeof(buf), 0x7A, steer);
  ASSERT_EQ(n, 13u);
  EXPECT_EQ(buf[0], 0xA5);
  EXPECT_EQ(buf[1], 0x5A);
  EXPECT_EQ(buf[2], static_cast<uint8_t>(proto::kCmdSteeringAngle));
  EXPECT_EQ(buf[3], 0x7A);
  EXPECT_EQ(proto::FrameGetInt16(proto::Frame{}, 0), 0);

  proto::Frame f;
  ASSERT_EQ(proto::ParseFrame(buf, n, &f), proto::ParseResult::kOk);
  EXPECT_EQ(f.seq, 0x7A);
  EXPECT_EQ(ReadChannels(f, 4), (std::vector<int16_t>{900, -900, 900, -900}));
  EXPECT_TRUE(proto::CheckChecksum(buf, n));
}

TEST(Frames, ArmAndGripperLayout) {
  msb::ArmArray arm{0, 600, 1200, 2500};
  uint8_t buf[proto::kMaxFrameSize];
  const auto arm_n = msb::EncodeArm(buf, sizeof(buf), 1, arm);
  EXPECT_EQ(arm_n, proto::FrameSize(proto::kCmdArmAngle));
  EXPECT_EQ(buf[2], static_cast<uint8_t>(proto::kCmdArmAngle));

  const auto gripper_n = msb::EncodeGripper(buf, sizeof(buf), 2, proto::kGripperOpen);
  EXPECT_EQ(gripper_n, proto::FrameSize(proto::kCmdGripper));
  EXPECT_EQ(buf[2], static_cast<uint8_t>(proto::kCmdGripper));
  EXPECT_EQ(buf[4], proto::kGripperOpen);
  EXPECT_TRUE(proto::CheckChecksum(buf, gripper_n));
}

TEST(Frames, ArmClampsToJointRange) {
  msb::ArmArray arm{-50, 600, 1800, 4000};
  uint8_t buf[proto::kMaxFrameSize];
  msb::EncodeArm(buf, sizeof(buf), 0, arm);
  proto::Frame f;
  ASSERT_EQ(proto::ParseFrame(buf, proto::FrameSize(proto::kCmdArmAngle), &f),
            proto::ParseResult::kOk);
  EXPECT_EQ(ReadChannels(f, 4), (std::vector<int16_t>{0, 600, 1800, 3600}));
}

TEST(Frames, RockerLayoutAndClamping) {
  msb::RockerArray rocker{-900, -300, 350, 900};
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = msb::EncodeRocker(buf, sizeof(buf), 0, rocker);
  EXPECT_EQ(n, proto::FrameSize(proto::kCmdRockerAngle));
  proto::Frame f;
  ASSERT_EQ(proto::ParseFrame(buf, n, &f), proto::ParseResult::kOk);
  EXPECT_EQ(ReadChannels(f, 4), (std::vector<int16_t>{-600, -300, 350, 600}));
}

TEST(StreamParser, RestoresFramesSplitByteByByte) {
  msb::StreamFrameParser parser;
  const auto f1 = SteeringFrame({10, 20, 30, 40}, 1);
  const auto f2 = SteeringFrame({50, 60, 70, 80}, 2);
  std::vector<uint8_t> stream = f1;
  stream.insert(stream.end(), f2.begin(), f2.end());

  std::vector<proto::Frame> out;
  for (uint8_t b : stream) parser.Feed(&b, 1, &out);
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[0].seq, 1);
  EXPECT_EQ(ReadChannels(out[0], 4), (std::vector<int16_t>{10, 20, 30, 40}));
  EXPECT_EQ(out[1].seq, 2);
}

TEST(StreamParser, DropsCorruptFrameAndResyncs) {
  msb::StreamFrameParser parser;
  auto corrupt = SteeringFrame({1, 2, 3, 4});
  corrupt[5] ^= 0xFF;
  const auto good = SteeringFrame({1, 2, 3, 4});
  std::vector<uint8_t> stream = corrupt;
  stream.insert(stream.end(), good.begin(), good.end());

  std::vector<proto::Frame> out;
  parser.Feed(stream.data(), stream.size(), &out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(proto::FrameGetInt16(out[0], 0), 1);
}

TEST(StreamParser, ResyncsAfterGarbageBeforeHeader) {
  msb::StreamFrameParser parser;
  std::vector<uint8_t> stream = {0x00, 0xFF, 0xA5, 0x11, 0x22};
  const auto good = SteeringFrame({7, 8, 9, 10});
  stream.insert(stream.end(), good.begin(), good.end());
  std::vector<proto::Frame> out;
  parser.Feed(stream.data(), stream.size(), &out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(ReadChannels(out[0], 4), (std::vector<int16_t>{7, 8, 9, 10}));
}

TEST(StreamParser, BoundsBufferOnLargeMalformedBurstAndRecovers) {
  msb::StreamFrameParser parser;
  std::vector<uint8_t> stream(20000, 0x55);
  const auto good = SteeringFrame({11, 22, 33, 44});
  stream.insert(stream.end(), good.begin(), good.end());
  std::vector<proto::Frame> out;
  parser.Feed(stream.data(), stream.size(), &out);
  EXPECT_EQ(parser.buffered(), 0u);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(ReadChannels(out[0], 4), (std::vector<int16_t>{11, 22, 33, 44}));
}

TEST(StreamParser, PreservesPendingPartialFrameAcrossLargeChunk) {
  msb::StreamFrameParser parser;
  const auto good = SteeringFrame({21, 22, 23, 24});
  std::vector<proto::Frame> out;
  parser.Feed(good.data(), 7, &out);
  EXPECT_TRUE(out.empty());
  EXPECT_EQ(parser.buffered(), 7u);
  std::vector<uint8_t> tail(good.begin() + 7, good.end());
  tail.insert(tail.end(), 5000, 0x55);
  parser.Feed(tail.data(), tail.size(), &out);
  EXPECT_EQ(parser.buffered(), 0u);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(ReadChannels(out[0], 4), (std::vector<int16_t>{21, 22, 23, 24}));
}

TEST(Feedback, DecodesStateTelemetry) {
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = proto::EncodeState(buf, sizeof(buf), 0x33, 0x03, proto::kFbErrorProtocol,
                                    0x02, 0x32, 7, 9, 123456u);
  proto::Frame f;
  ASSERT_EQ(proto::ParseFrame(buf, n, &f), proto::ParseResult::kOk);
  const auto fb = msb::DecodeStateFrame(f);
  EXPECT_EQ(fb.seq, 0x33);
  EXPECT_EQ(fb.state, 0x03);
  EXPECT_EQ(fb.error_flags, proto::kFbErrorProtocol);
  EXPECT_EQ(fb.estop_reason, 0x02);
  EXPECT_EQ(fb.last_rx_seq, 0x32);
  EXPECT_EQ(fb.rx_crc_err, 7);
  EXPECT_EQ(fb.bus_err_cnt, 9);
  EXPECT_EQ(fb.uptime_ms, 123456u);
  EXPECT_TRUE(fb.HasProtocolError());
  EXPECT_TRUE(fb.EstopActive());
  EXPECT_FALSE(fb.has_encoders);  // v2 kFbState has no drive encoder payload
  EXPECT_NE(fb.Describe().find("estop=2"), std::string::npos);
}

TEST(Feedback, IgnoresNonStateFrame) {
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = msb::EncodeGripper(buf, sizeof(buf), 0, proto::kGripperStop);
  proto::Frame f;
  ASSERT_EQ(proto::ParseFrame(buf, n, &f), proto::ParseResult::kOk);
  const auto fb = msb::DecodeStateFrame(f);
  EXPECT_FALSE(fb.HasProtocolError());
  EXPECT_EQ(fb.state, 0u);
}

TEST(Feedback, DecodesImuFrame) {
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = proto::EncodeImu(buf, sizeof(buf), 0, 900, 0xFF);
  proto::Frame f;
  ASSERT_EQ(proto::ParseFrame(buf, n, &f), proto::ParseResult::kOk);
  const auto imu = msb::DecodeImuFrame(f);
  EXPECT_EQ(imu.yaw_tenths, 900);
  EXPECT_EQ(imu.calib, 0xFF);
}

TEST(Feedback, DecodesSteerAndServoHealthFrames) {
  uint8_t buf[proto::kMaxFrameSize];
  int16_t steer[4] = {100, -200, 300, -400};
  const auto n = proto::EncodeSteerFeedback(buf, sizeof(buf), 3, steer);
  proto::Frame f;
  ASSERT_EQ(proto::ParseFrame(buf, n, &f), proto::ParseResult::kOk);
  const auto sf = msb::DecodeSteerFeedbackFrame(f);
  EXPECT_EQ(sf.angles_tenths[0], 100);
  EXPECT_EQ(sf.angles_tenths[3], -400);

  const auto hn = proto::EncodeServoHealth(buf, sizeof(buf), 4, 8, -150, 420, 118, 41, 0x04);
  ASSERT_EQ(proto::ParseFrame(buf, hn, &f), proto::ParseResult::kOk);
  const auto h = msb::DecodeServoHealthFrame(f);
  EXPECT_EQ(h.servo_id, 8);
  EXPECT_EQ(h.pos_tenths, -150);
  EXPECT_EQ(h.load_permille, 420);
  EXPECT_EQ(h.volt_dv, 118);
  EXPECT_EQ(h.temp_c, 41);
  EXPECT_EQ(h.hw_error, 0x04);
}

TEST(Imu, YawTenthsToQuat) {
  const auto q0 = msb::YawTenthsToQuat(0);
  EXPECT_DOUBLE_EQ(q0.z, 0.0);
  EXPECT_DOUBLE_EQ(q0.w, 1.0);
  const auto q90 = msb::YawTenthsToQuat(900);
  EXPECT_NEAR(q90.z, 0.7071067811865476, 1e-9);
  EXPECT_NEAR(q90.w, 0.7071067811865476, 1e-9);
}
