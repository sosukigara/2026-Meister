#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "umeonigiri_serial_bridge/m5stack_imu_parser.hpp"

namespace umeonigiri_serial_bridge {
namespace {

TEST(M5ImuParserTest, DecodesSplitAndNoisyStream) {
  meister_imu::protocol::Sample in;
  in.timestamp_ms = 123456;
  in.accel[0] = 1000;
  in.accel[1] = -500;
  in.accel[2] = 0;
  in.gyro[0] = 0;
  in.gyro[1] = 0;
  in.gyro[2] = 9000;  // 90 deg/s
  in.yaw_centideg = 9000;  // 90.00 deg
  in.status = 0;

  uint8_t frame[meister_imu::protocol::kFrameSize];
  const size_t n = meister_imu::protocol::EncodeFrame(frame, sizeof(frame), in);
  ASSERT_EQ(n, meister_imu::protocol::kFrameSize);

  M5ImuStreamParser parser;
  std::vector<meister_imu::protocol::Sample> out;

  // Prepend garbage bytes + split the valid frame across two Feed() calls
  const uint8_t noise[3] = {0x12, 0xA5, 0x00};
  parser.Feed(noise, sizeof(noise), &out);
  EXPECT_TRUE(out.empty());

  parser.Feed(frame, 7, &out);
  EXPECT_TRUE(out.empty());

  parser.Feed(frame + 7, n - 7, &out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].timestamp_ms, 123456u);
  EXPECT_EQ(out[0].yaw_centideg, 9000u);
  EXPECT_EQ(out[0].gyro[2], 9000);
}

TEST(M5ImuParserTest, RejectsBadChecksum) {
  meister_imu::protocol::Sample in;
  uint8_t frame[meister_imu::protocol::kFrameSize];
  ASSERT_EQ(meister_imu::protocol::EncodeFrame(frame, sizeof(frame), in),
            meister_imu::protocol::kFrameSize);
  frame[meister_imu::protocol::kFrameSize - 1] ^= 0xFF;

  M5ImuStreamParser parser;
  std::vector<meister_imu::protocol::Sample> out;
  parser.Feed(frame, sizeof(frame), &out);
  EXPECT_TRUE(out.empty());
  EXPECT_GT(parser.dropped_bytes(), 0u);
}

TEST(M5ImuParserTest, UnitConversions) {
  const auto q = CentiDegYawToQuat(18000);  // 180 deg
  EXPECT_NEAR(q.z, 1.0, 1e-6);
  EXPECT_NEAR(q.w, 0.0, 1e-6);

  EXPECT_NEAR(MilliGToMps2(1000), 9.80665, 1e-5);
  EXPECT_NEAR(CentiDegPerSecToRadPerSec(18000), 3.14159265, 1e-6);
}

TEST(M5ImuParserTest, ClearDiscardsPartialFrame) {
  meister_imu::protocol::Sample in;
  in.timestamp_ms = 42;
  uint8_t frame[meister_imu::protocol::kFrameSize];
  ASSERT_EQ(meister_imu::protocol::EncodeFrame(frame, sizeof(frame), in),
            meister_imu::protocol::kFrameSize);

  M5ImuStreamParser parser;
  std::vector<meister_imu::protocol::Sample> out;
  parser.Feed(frame, 5, &out);
  EXPECT_TRUE(out.empty());

  parser.Clear();
  parser.Feed(frame, sizeof(frame), &out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].timestamp_ms, 42u);
  EXPECT_EQ(parser.dropped_bytes(), 0u);
}

TEST(M5ImuParserTest, BoundsBufferOnLargeMalformedBurstAndRecovers) {
  meister_imu::protocol::Sample in{};
  in.timestamp_ms = 999;
  in.yaw_centideg = 4500;
  uint8_t frame[meister_imu::protocol::kFrameSize];
  ASSERT_EQ(meister_imu::protocol::EncodeFrame(frame, sizeof(frame), in),
            meister_imu::protocol::kFrameSize);

  std::vector<uint8_t> stream(20000, 0x33);
  stream.insert(stream.end(), frame, frame + sizeof(frame));

  M5ImuStreamParser parser;
  std::vector<meister_imu::protocol::Sample> out;
  parser.Feed(stream.data(), stream.size(), &out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].timestamp_ms, 999u);
  EXPECT_EQ(out[0].yaw_centideg, 4500u);
  EXPECT_EQ(parser.dropped_bytes(), 20000u);
}

TEST(M5ImuParserTest, DropsLeadingNonHeaderBytesImmediately) {
  const uint8_t noise[5] = {0x01, 0x02, 0x03, 0x04, 0x05};
  M5ImuStreamParser parser;
  std::vector<meister_imu::protocol::Sample> out;
  parser.Feed(noise, sizeof(noise), &out);
  EXPECT_TRUE(out.empty());
  EXPECT_EQ(parser.dropped_bytes(), 5u);
}

TEST(M5ImuParserTest, PreservesPendingPartialFrameAcrossLargeChunk) {
  meister_imu::protocol::Sample in{};
  in.timestamp_ms = 777;
  in.yaw_centideg = 1234;
  uint8_t frame[meister_imu::protocol::kFrameSize];
  ASSERT_EQ(meister_imu::protocol::EncodeFrame(frame, sizeof(frame), in),
            meister_imu::protocol::kFrameSize);

  M5ImuStreamParser parser;
  std::vector<meister_imu::protocol::Sample> out;
  parser.Feed(frame, 5, &out);
  EXPECT_TRUE(out.empty());

  std::vector<uint8_t> tail(frame + 5, frame + sizeof(frame));
  tail.insert(tail.end(), 5000, 0x55);
  parser.Feed(tail.data(), tail.size(), &out);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].timestamp_ms, 777u);
  EXPECT_EQ(out[0].yaw_centideg, 1234u);
  EXPECT_EQ(parser.dropped_bytes(), 5000u);
}

}  // namespace
}  // namespace umeonigiri_serial_bridge
