#include <unity.h>

#include <stdint.h>

#include "meister_protocol.h"

using namespace meister;

static void roundtrip(const uint8_t* buf, size_t n, proto::TypeId type, uint8_t seq) {
  TEST_ASSERT_EQUAL_UINT(proto::FrameSize(type), n);
  TEST_ASSERT_EQUAL_UINT8(0xA5, buf[0]);
  TEST_ASSERT_EQUAL_UINT8(0x5A, buf[1]);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(type), buf[2]);
  TEST_ASSERT_EQUAL_UINT8(seq, buf[3]);
  TEST_ASSERT_TRUE(proto::CheckChecksum(buf, n));
  proto::Frame f;
  TEST_ASSERT_EQUAL(proto::ParseResult::kOk, proto::ParseFrame(buf, n, &f));
  TEST_ASSERT_EQUAL(type, f.type);
  TEST_ASSERT_EQUAL_UINT8(seq, f.seq);
  TEST_ASSERT_EQUAL_UINT(n, f.frameSize);
}

void test_crc8_known_vector(void) {
  const uint8_t data[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  TEST_ASSERT_EQUAL_UINT8(0xA1, proto::Crc8Maxim(data, sizeof(data)));
}

void test_roundtrip_steering_angle(void) {
  const int16_t ang[proto::kNumSteeringServos] = {-900, 0, 450, 900};
  uint8_t buf[proto::kMaxFrameSize];
  const size_t n = proto::EncodeSteeringAngle(buf, sizeof(buf), 7, ang);
  roundtrip(buf, n, proto::kCmdSteeringAngle, 7);
  proto::Frame f;
  proto::ParseFrame(buf, n, &f);
  for (size_t i = 0; i < proto::kNumSteeringServos; ++i) {
    TEST_ASSERT_EQUAL_INT16(ang[i], proto::FrameGetInt16(f, i * 2));
  }
}

void test_roundtrip_arm_angle(void) {
  const int16_t ang[proto::kNumArmServos] = {0, 600, 1200, 3600};
  uint8_t buf[proto::kMaxFrameSize];
  const size_t n = proto::EncodeArmAngle(buf, sizeof(buf), 8, ang);
  roundtrip(buf, n, proto::kCmdArmAngle, 8);
  proto::Frame f;
  proto::ParseFrame(buf, n, &f);
  for (size_t i = 0; i < proto::kNumArmServos; ++i) {
    TEST_ASSERT_EQUAL_INT16(ang[i], proto::FrameGetInt16(f, i * 2));
  }
}

void test_roundtrip_gripper_and_angle(void) {
  uint8_t buf[proto::kMaxFrameSize];
  size_t n = proto::EncodeGripper(buf, sizeof(buf), 9, proto::kGripperOpen, 0);
  roundtrip(buf, n, proto::kCmdGripper, 9);
  proto::Frame f;
  proto::ParseFrame(buf, n, &f);
  TEST_ASSERT_EQUAL_UINT8(proto::kGripperOpen, proto::FrameGetU8(f, 0));

  n = proto::EncodeGripper(buf, sizeof(buf), 10, proto::kGripperAngle, 425);
  proto::ParseFrame(buf, n, &f);
  TEST_ASSERT_EQUAL_UINT8(proto::kGripperAngle, proto::FrameGetU8(f, 0));
  TEST_ASSERT_EQUAL_INT16(425, proto::FrameGetInt16(f, 1));
}

void test_roundtrip_rocker(void) {
  const int16_t ang[proto::kNumRockerAxes] = {-600, -300, 300, 600};
  uint8_t buf[proto::kMaxFrameSize];
  const size_t n = proto::EncodeRockerAngle(buf, sizeof(buf), 11, ang);
  roundtrip(buf, n, proto::kCmdRockerAngle, 11);
  proto::Frame f;
  proto::ParseFrame(buf, n, &f);
  for (size_t i = 0; i < proto::kNumRockerAxes; ++i) {
    TEST_ASSERT_EQUAL_INT16(ang[i], proto::FrameGetInt16(f, i * 2));
  }
}

void test_roundtrip_estop_and_heartbeat(void) {
  uint8_t buf[proto::kMaxFrameSize];
  size_t n = proto::EncodeEstop(buf, sizeof(buf), 12, true, proto::kEstopSourceFoc);
  roundtrip(buf, n, proto::kCmdEstop, 12);
  proto::Frame f;
  proto::ParseFrame(buf, n, &f);
  TEST_ASSERT_EQUAL_UINT8(1, proto::FrameGetU8(f, 0));
  TEST_ASSERT_EQUAL_UINT8(proto::kEstopSourceFoc, proto::FrameGetU8(f, 1));

  n = proto::EncodeHeartbeat(buf, sizeof(buf), 13, 0x12345678u, 0x01);
  roundtrip(buf, n, proto::kCmdHeartbeat, 13);
  proto::ParseFrame(buf, n, &f);
  TEST_ASSERT_EQUAL_UINT32(0x12345678u, proto::FrameGetU32(f, 0));
  TEST_ASSERT_EQUAL_UINT8(0x01, proto::FrameGetU8(f, 4));
}

void test_roundtrip_state_feedback(void) {
  uint8_t buf[proto::kMaxFrameSize];
  const size_t n = proto::EncodeState(buf, sizeof(buf), 14, 0x03, proto::kFbErrorServo,
                                      0x02, 0x0D, 5, 9, 987654u);
  roundtrip(buf, n, proto::kFbState, 14);
  proto::Frame f;
  proto::ParseFrame(buf, n, &f);
  TEST_ASSERT_EQUAL_UINT8(0x03, proto::FrameGetU8(f, 0));
  TEST_ASSERT_EQUAL_UINT8(proto::kFbErrorServo, proto::FrameGetU8(f, 1));
  TEST_ASSERT_EQUAL_UINT8(0x02, proto::FrameGetU8(f, 2));
  TEST_ASSERT_EQUAL_UINT8(0x0D, proto::FrameGetU8(f, 3));
  TEST_ASSERT_EQUAL_UINT16(5, proto::FrameGetU16(f, 4));
  TEST_ASSERT_EQUAL_UINT16(9, proto::FrameGetU16(f, 6));
  TEST_ASSERT_EQUAL_UINT32(987654u, proto::FrameGetU32(f, 8));
}

void test_roundtrip_other_feedback(void) {
  uint8_t buf[proto::kMaxFrameSize];
  size_t n = proto::EncodeError(buf, sizeof(buf), 15, 0xAB, 4, -42);
  roundtrip(buf, n, proto::kFbError, 15);
  proto::Frame f;
  proto::ParseFrame(buf, n, &f);
  TEST_ASSERT_EQUAL_UINT8(0xAB, proto::FrameGetU8(f, 0));
  TEST_ASSERT_EQUAL_UINT8(4, proto::FrameGetU8(f, 1));
  TEST_ASSERT_EQUAL_INT16(-42, proto::FrameGetInt16(f, 2));

  n = proto::EncodeImu(buf, sizeof(buf), 16, 900, 0xFF);
  roundtrip(buf, n, proto::kFbImu, 16);
  proto::ParseFrame(buf, n, &f);
  TEST_ASSERT_EQUAL_INT16(900, proto::FrameGetInt16(f, 0));
  TEST_ASSERT_EQUAL_UINT8(0xFF, proto::FrameGetU8(f, 2));

  const int16_t arm[proto::kNumArmServos] = {1800, -1, 2831, 619};
  n = proto::EncodeArmFeedback(buf, sizeof(buf), 17, arm);
  roundtrip(buf, n, proto::kFbArmAngle, 17);
  proto::ParseFrame(buf, n, &f);
  for (size_t i = 0; i < proto::kNumArmServos; ++i) {
    TEST_ASSERT_EQUAL_INT16(arm[i], proto::FrameGetInt16(f, i * 2));
  }

  const int16_t steer[proto::kNumSteeringServos] = {-100, 100, -900, 900};
  n = proto::EncodeSteerFeedback(buf, sizeof(buf), 18, steer);
  roundtrip(buf, n, proto::kFbSteerAngle, 18);
  proto::ParseFrame(buf, n, &f);
  for (size_t i = 0; i < proto::kNumSteeringServos; ++i) {
    TEST_ASSERT_EQUAL_INT16(steer[i], proto::FrameGetInt16(f, i * 2));
  }

  n = proto::EncodeServoHealth(buf, sizeof(buf), 19, 8, -150, 420, 118, 41, 0x04);
  roundtrip(buf, n, proto::kFbServoHealth, 19);
  proto::ParseFrame(buf, n, &f);
  TEST_ASSERT_EQUAL_UINT8(8, proto::FrameGetU8(f, 0));
  TEST_ASSERT_EQUAL_INT16(-150, proto::FrameGetInt16(f, 1));
  TEST_ASSERT_EQUAL_INT16(420, proto::FrameGetInt16(f, 3));
  TEST_ASSERT_EQUAL_UINT8(118, proto::FrameGetU8(f, 5));
  TEST_ASSERT_EQUAL_UINT8(41, proto::FrameGetU8(f, 6));
  TEST_ASSERT_EQUAL_UINT8(0x04, proto::FrameGetU8(f, 7));
}

void test_reject_errors_and_truncated(void) {
  uint8_t buf[proto::kMaxFrameSize];
  const size_t n = proto::EncodeHeartbeat(buf, sizeof(buf), 1, 0, 0);
  proto::Frame f;

  buf[0] = 0x00;
  TEST_ASSERT_EQUAL(proto::ParseResult::kBadHeader, proto::ParseFrame(buf, n, &f));
  buf[0] = 0xA5;
  buf[1] = 0x00;
  TEST_ASSERT_EQUAL(proto::ParseResult::kBadHeader, proto::ParseFrame(buf, n, &f));
  buf[1] = 0x5A;
  buf[n - 1] ^= 0xFF;
  TEST_ASSERT_EQUAL(proto::ParseResult::kBadChecksum, proto::ParseFrame(buf, n, &f));

  buf[2] = 0x7F;
  TEST_ASSERT_EQUAL(proto::ParseResult::kUnknownType, proto::ParseFrame(buf, n, &f));

  const size_t good = proto::EncodeHeartbeat(buf, sizeof(buf), 1, 0, 0);
  TEST_ASSERT_EQUAL(proto::ParseResult::kNeedMore, proto::ParseFrame(buf, good - 1, &f));
}

void test_frame_sizes_fixed(void) {
  TEST_ASSERT_EQUAL_UINT(13, proto::FrameSize(proto::kCmdSteeringAngle));
  TEST_ASSERT_EQUAL_UINT(13, proto::FrameSize(proto::kCmdArmAngle));
  TEST_ASSERT_EQUAL_UINT(8, proto::FrameSize(proto::kCmdGripper));
  TEST_ASSERT_EQUAL_UINT(13, proto::FrameSize(proto::kCmdRockerAngle));
  TEST_ASSERT_EQUAL_UINT(7, proto::FrameSize(proto::kCmdEstop));
  TEST_ASSERT_EQUAL_UINT(10, proto::FrameSize(proto::kCmdHeartbeat));
  TEST_ASSERT_EQUAL_UINT(17, proto::FrameSize(proto::kFbState));
  TEST_ASSERT_EQUAL_UINT(9, proto::FrameSize(proto::kFbError));
  TEST_ASSERT_EQUAL_UINT(13, proto::FrameSize(proto::kFbSteerAngle));
  TEST_ASSERT_EQUAL_UINT(13, proto::FrameSize(proto::kFbServoHealth));
}

void test_insufficient_buffer_and_null(void) {
  uint8_t small[4];
  const int16_t ang[proto::kNumSteeringServos] = {0, 0, 0, 0};
  TEST_ASSERT_EQUAL_UINT(0, proto::EncodeSteeringAngle(small, sizeof(small), 0, ang));
  TEST_ASSERT_EQUAL_UINT(0, proto::EncodeSteeringAngle(nullptr, 64, 0, ang));
}

void test_stream_decoder_sliding_resync(void) {
  proto::StreamDecoder dec;
  const int16_t ang[proto::kNumSteeringServos] = {10, 20, 30, 40};
  uint8_t buf[proto::kMaxFrameSize];
  const size_t n = proto::EncodeSteeringAngle(buf, sizeof(buf), 3, ang);

  // Garbage with a false 0xA5 followed by a valid frame.
  const uint8_t garbage[] = {0x00, 0xA5, 0x11, 0xA5};
  proto::Frame out;
  bool got = false;
  for (size_t i = 0; i < sizeof(garbage); ++i) {
    got = dec.feedByte(garbage[i], &out) || got;
  }
  for (size_t i = 0; i < n; ++i) {
    got = dec.feedByte(buf[i], &out) || got;
  }
  TEST_ASSERT_TRUE(got);
  TEST_ASSERT_EQUAL(proto::kCmdSteeringAngle, out.type);
  TEST_ASSERT_EQUAL_UINT8(3, out.seq);
  TEST_ASSERT_EQUAL_INT16(40, proto::FrameGetInt16(out, 6));
}

int main(void) {
  UNITY_BEGIN();
  RUN_TEST(test_crc8_known_vector);
  RUN_TEST(test_roundtrip_steering_angle);
  RUN_TEST(test_roundtrip_arm_angle);
  RUN_TEST(test_roundtrip_gripper_and_angle);
  RUN_TEST(test_roundtrip_rocker);
  RUN_TEST(test_roundtrip_estop_and_heartbeat);
  RUN_TEST(test_roundtrip_state_feedback);
  RUN_TEST(test_roundtrip_other_feedback);
  RUN_TEST(test_reject_errors_and_truncated);
  RUN_TEST(test_frame_sizes_fixed);
  RUN_TEST(test_insufficient_buffer_and_null);
  RUN_TEST(test_stream_decoder_sliding_resync);
  return UNITY_END();
}
