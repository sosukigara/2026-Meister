#include <gtest/gtest.h>

#include <vector>

#include "umeonigiri_serial_bridge/frames.hpp"
#include "umeonigiri_serial_bridge/serial_io.hpp"
#include "umeonigiri_serial_bridge/stream_parser.hpp"

namespace msb = umeonigiri_serial_bridge;
namespace proto = meister::proto;

namespace {

std::vector<uint8_t> VelocityFrame(std::initializer_list<int16_t> vals) {
  msb::VelocityArray a{};
  std::size_t i = 0;
  for (int16_t v : vals) a[i++] = v;
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = msb::EncodeVelocity(buf, sizeof(buf), a);
  return {buf, buf + n};
}

std::vector<uint8_t> SteeringFrame(std::initializer_list<int16_t> vals) {
  msb::SteeringArray a{};
  std::size_t i = 0;
  for (int16_t v : vals) a[i++] = v;
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = msb::EncodeSteering(buf, sizeof(buf), a);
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

TEST(Frames, MotorVelocityLayout) {
  const auto frame = VelocityFrame({1000, 500, 0, -500, -1000, 321});
  EXPECT_EQ(frame.size(), 15u);
  EXPECT_EQ(frame[0], proto::kHeaderByte);
  EXPECT_EQ(frame[1], static_cast<uint8_t>(proto::kCmdMotorVelocity));
  EXPECT_EQ(frame[2], 0xE8);
  EXPECT_EQ(frame[3], 0x03);
  EXPECT_EQ(frame[4], 0xF4);
  EXPECT_EQ(frame[5], 0x01);
  EXPECT_EQ(frame[6], 0x00);
  EXPECT_EQ(frame[7], 0x00);
  EXPECT_EQ(frame[8], 0x0C);
  EXPECT_EQ(frame[9], 0xFE);
  EXPECT_EQ(proto::ComputeChecksum(frame.data(), frame.size()), 0u);
}

TEST(Frames, SteeringClampsToFirmwareRange) {
  const auto frame = SteeringFrame({900, -900, 2000, -2000, 123, -123});
  EXPECT_EQ(frame.size(), 15u);
  EXPECT_EQ(frame[1], static_cast<uint8_t>(proto::kCmdSteeringAngle));

  msb::StreamFrameParser parser;
  std::vector<proto::Frame> out;
  parser.Feed(frame.data(), frame.size(), &out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(ReadChannels(out[0], 6),
            (std::vector<int16_t>{900, -900, 900, -900, 123, -123}));
}

TEST(Frames, ArmAndGripperLayout) {
  msb::ArmArray arm{};
  arm = {0, 600, 1200, 2500};
  uint8_t buf[proto::kMaxFrameSize];
  const auto arm_n = msb::EncodeArm(buf, sizeof(buf), arm);
  EXPECT_EQ(arm_n, 11u);
  EXPECT_EQ(buf[1], static_cast<uint8_t>(proto::kCmdArmAngle));

  const auto gripper_n = msb::EncodeGripper(buf, sizeof(buf), proto::kGripperOpen);
  EXPECT_EQ(gripper_n, 4u);
  EXPECT_EQ(buf[0], proto::kHeaderByte);
  EXPECT_EQ(buf[1], static_cast<uint8_t>(proto::kCmdGripper));
  EXPECT_EQ(buf[2], proto::kGripperOpen);
  EXPECT_EQ(proto::ComputeChecksum(buf, gripper_n), 0u);
}

TEST(Frames, ArmClampsToJointRange) {
  msb::ArmArray arm{-50, 600, 1800, 4000};
  uint8_t buf[proto::kMaxFrameSize];
  msb::EncodeArm(buf, sizeof(buf), arm);
  msb::StreamFrameParser parser;
  std::vector<proto::Frame> out;
  parser.Feed(buf, 11, &out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(ReadChannels(out[0], 4), (std::vector<int16_t>{0, 600, 1800, 3600}));
}

TEST(Frames, RockerLayoutAndClamping) {
  msb::RockerArray rocker{-900, -300, 350, 900};
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = msb::EncodeRocker(buf, sizeof(buf), rocker);
  EXPECT_EQ(n, 11u);
  EXPECT_EQ(buf[1], static_cast<uint8_t>(proto::kCmdRockerAngle));
  msb::StreamFrameParser parser;
  std::vector<proto::Frame> out;
  parser.Feed(buf, n, &out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(ReadChannels(out[0], 4), (std::vector<int16_t>{-600, -300, 350, 600}));
}

TEST(StreamParser, RestoresFramesSplitByteByByte) {
  msb::StreamFrameParser parser;
  const auto f1 = VelocityFrame({100, -200, 300, -400, 500, -600});
  const auto f2 = SteeringFrame({10, 20, 30, 40, 50, 60});
  std::vector<uint8_t> stream = f1;
  stream.insert(stream.end(), f2.begin(), f2.end());

  std::vector<proto::Frame> out;
  for (uint8_t b : stream) {
    parser.Feed(&b, 1, &out);
  }
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[0].type, proto::kCmdMotorVelocity);
  EXPECT_EQ(ReadChannels(out[0], 6),
            (std::vector<int16_t>{100, -200, 300, -400, 500, -600}));
  EXPECT_EQ(out[1].type, proto::kCmdSteeringAngle);
}

TEST(StreamParser, DropsCorruptFrameAndResyncs) {
  msb::StreamFrameParser parser;
  auto corrupt = VelocityFrame({1, 2, 3, 4, 5, 6});
  corrupt[5] ^= 0xFF;
  const auto good = VelocityFrame({1, 2, 3, 4, 5, 6});

  std::vector<uint8_t> stream = corrupt;
  stream.insert(stream.end(), good.begin(), good.end());

  std::vector<proto::Frame> out;
  parser.Feed(stream.data(), stream.size(), &out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(proto::FrameGetInt16(out[0], 0), 1);
  EXPECT_TRUE(proto::CheckChecksum(good.data(), good.size()));
}

TEST(StreamParser, ResyncsAfterGarbageBeforeHeader) {
  msb::StreamFrameParser parser;
  std::vector<uint8_t> stream = {0x00, 0xFF, 0xA5, 0x11, 0x22};
  const auto good = VelocityFrame({7, 8, 9, 10, 11, 12});
  stream.insert(stream.end(), good.begin(), good.end());

  std::vector<proto::Frame> out;
  parser.Feed(stream.data(), stream.size(), &out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(ReadChannels(out[0], 6), (std::vector<int16_t>{7, 8, 9, 10, 11, 12}));
}

TEST(StreamParser, BoundsBufferOnLargeMalformedBurstAndRecovers) {
  msb::StreamFrameParser parser;
  std::vector<uint8_t> stream(20000, 0x55);
  const auto good = VelocityFrame({11, 22, 33, 44, 55, 66});
  stream.insert(stream.end(), good.begin(), good.end());

  std::vector<proto::Frame> out;
  parser.Feed(stream.data(), stream.size(), &out);
  EXPECT_EQ(parser.buffered(), 0u);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(ReadChannels(out[0], 6), (std::vector<int16_t>{11, 22, 33, 44, 55, 66}));
}

TEST(StreamParser, PreservesPendingPartialFrameAcrossLargeChunk) {
  msb::StreamFrameParser parser;
  const auto good = VelocityFrame({21, 22, 23, 24, 25, 26});

  std::vector<proto::Frame> out;
  parser.Feed(good.data(), 7, &out);
  EXPECT_TRUE(out.empty());
  EXPECT_EQ(parser.buffered(), 7u);

  std::vector<uint8_t> tail(good.begin() + 7, good.end());
  tail.insert(tail.end(), 5000, 0x55);
  parser.Feed(tail.data(), tail.size(), &out);
  EXPECT_EQ(parser.buffered(), 0u);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(ReadChannels(out[0], 6), (std::vector<int16_t>{21, 22, 23, 24, 25, 26}));
}

TEST(Feedback, DecodesStateAndFlags) {
  uint8_t buf[proto::kMaxFrameSize];
  int16_t encoders[proto::kNumDriveMotors] = {1, 2, 3, 4, 5, 6};
  const auto n = proto::EncodeState(buf, sizeof(buf), encoders, 0x03,
                                    proto::kFbErrorProtocol);
  proto::Frame f;
  ASSERT_EQ(proto::ParseFrame(buf, n, &f), proto::ParseResult::kOk);

  const auto fb = msb::DecodeStateFrame(f);
  EXPECT_EQ(fb.state, 0x03);
  EXPECT_EQ(fb.error_flags, proto::kFbErrorProtocol);
  EXPECT_TRUE(fb.HasProtocolError());
  EXPECT_NE(fb.Describe().find("error=0x08"), std::string::npos);
}

TEST(Feedback, IgnoresNonStateFrame) {
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = msb::EncodeGripper(buf, sizeof(buf), proto::kGripperStop);
  proto::Frame f;
  ASSERT_EQ(proto::ParseFrame(buf, n, &f), proto::ParseResult::kOk);
  const auto fb = msb::DecodeStateFrame(f);
  EXPECT_FALSE(fb.HasProtocolError());
  EXPECT_EQ(fb.state, 0u);
}

TEST(Feedback, DecodesImuFrame) {
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = proto::EncodeImu(buf, sizeof(buf), 900, 0xFF);
  proto::Frame f;
  ASSERT_EQ(proto::ParseFrame(buf, n, &f), proto::ParseResult::kOk);

  const auto imu = msb::DecodeImuFrame(f);
  EXPECT_EQ(imu.yaw_tenths, 900);
  EXPECT_EQ(imu.calib, 0xFF);
}

TEST(Feedback, IgnoresNonImuFrame) {
  uint8_t buf[proto::kMaxFrameSize];
  int16_t encoders[proto::kNumDriveMotors] = {};
  const auto n = proto::EncodeState(buf, sizeof(buf), encoders, 0, 0);
  proto::Frame f;
  ASSERT_EQ(proto::ParseFrame(buf, n, &f), proto::ParseResult::kOk);

  const auto imu = msb::DecodeImuFrame(f);
  EXPECT_EQ(imu.yaw_tenths, 0);
}

TEST(Imu, YawTenthsToQuat) {
  const auto q0 = msb::YawTenthsToQuat(0);
  EXPECT_DOUBLE_EQ(q0.z, 0.0);
  EXPECT_DOUBLE_EQ(q0.w, 1.0);
  const auto q90 = msb::YawTenthsToQuat(900);
  EXPECT_NEAR(q90.z, 0.7071067811865476, 1e-9);
  EXPECT_NEAR(q90.w, 0.7071067811865476, 1e-9);
}
