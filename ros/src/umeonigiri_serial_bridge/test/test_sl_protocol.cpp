#include <gtest/gtest.h>

#include <cstdint>

#include "sl_protocol.h"

TEST(SlProtocol, DualVelRoundtripAndCrc) {
  uint8_t buf[sl_proto::kMaxFrameSize];
  sl_proto::DualVelCommand cmd{325, -450, sl_proto::kCmdDualVelArm};
  const auto n = sl_proto::EncodeDualVel(buf, sizeof(buf), 0x2A, cmd);
  EXPECT_EQ(n, sl_proto::FrameSize(sl_proto::kCmdDualVel));
  EXPECT_EQ(buf[0], 0xAA);
  EXPECT_EQ(buf[1], 0x55);
  EXPECT_TRUE(sl_proto::CheckChecksum(buf, n));
  sl_proto::Frame f;
  ASSERT_TRUE(sl_proto::ParseFrame(buf, n, &f));
  EXPECT_EQ(f.seq, 0x2A);
  sl_proto::DualVelCommand out;
  ASSERT_TRUE(sl_proto::DecodeDualVel(f, &out));
  EXPECT_EQ(out.m0_rps_x100, 325);
  EXPECT_EQ(out.m1_rps_x100, -450);
  EXPECT_EQ(out.flags, sl_proto::kCmdDualVelArm);
}

TEST(SlProtocol, DualStateRoundtrip) {
  sl_proto::DualStateFeedback fb;
  fb.m0.wheel_mrad = 12345;
  fb.m0.vel_rps_x100 = 600;
  fb.m0.iq_ma = 850;
  fb.m0.id_ma = -220;
  fb.m0.st_flags = 3;
  fb.m1 = fb.m0;
  fb.vin_mv = 11800;
  fb.ibus_ma = 2400;
  fb.thermal_pct = 42;
  fb.fault_code = 1;
  fb.rx_crc_err = 2;
  uint8_t buf[sl_proto::kMaxFrameSize];
  const auto n = sl_proto::EncodeDualState(buf, sizeof(buf), 5, fb);
  EXPECT_EQ(n, 34u);
  sl_proto::Frame f;
  ASSERT_TRUE(sl_proto::ParseFrame(buf, n, &f));
  sl_proto::DualStateFeedback out;
  ASSERT_TRUE(sl_proto::DecodeDualState(f, &out));
  EXPECT_EQ(out.m0.wheel_mrad, 12345);
  EXPECT_EQ(out.m1.iq_ma, 850);
  EXPECT_EQ(out.vin_mv, 11800);
  EXPECT_EQ(out.ibus_ma, 2400);
  EXPECT_EQ(out.thermal_pct, 42);
  EXPECT_EQ(out.fault_code, 1);
  EXPECT_EQ(out.rx_crc_err, 2);
}

TEST(SlProtocol, CrcRejectsCorruption) {
  uint8_t buf[sl_proto::kMaxFrameSize];
  sl_proto::ConfigCommand cfg{2400, 2000, 1, 0};
  const auto n = sl_proto::EncodeConfig(buf, sizeof(buf), 1, cfg);
  buf[n - 1] ^= 0xFF;
  sl_proto::Frame f;
  EXPECT_FALSE(sl_proto::ParseFrame(buf, n, &f));
}

TEST(SlProtocol, StreamDecoderResyncsAfterFalseHeader) {
  uint8_t buf[sl_proto::kMaxFrameSize];
  const auto n = sl_proto::EncodeEstop(buf, sizeof(buf), 3, true, 2);
  const uint8_t garbage[] = {0x00, 0xAA, 0x11, 0xAA};
  sl_proto::StreamDecoder dec;
  sl_proto::Frame f;
  bool got = false;
  for (uint8_t b : garbage) got = dec.feedByte(b, &f) || got;
  for (size_t i = 0; i < n; ++i) got = dec.feedByte(buf[i], &f) || got;
  ASSERT_TRUE(got);
  EXPECT_EQ(f.type, sl_proto::kCmdEstop);
  bool engage = false;
  uint8_t reason = 0;
  ASSERT_TRUE(sl_proto::DecodeEstop(f, &engage, &reason));
  EXPECT_TRUE(engage);
  EXPECT_EQ(reason, 2);
}

TEST(SlProtocol, FramesAreFixedLength) {
  EXPECT_EQ(sl_proto::FrameSize(sl_proto::kCmdDualVel), 10u);
  EXPECT_EQ(sl_proto::FrameSize(sl_proto::kCmdConfig), 11u);
  EXPECT_EQ(sl_proto::FrameSize(sl_proto::kCmdEstop), 7u);
  EXPECT_EQ(sl_proto::FrameSize(sl_proto::kCmdCalib), 7u);
  EXPECT_EQ(sl_proto::FrameSize(sl_proto::kFbDualState), 34u);
  EXPECT_EQ(sl_proto::FrameSize(sl_proto::kFbFaultEvent), 15u);
  EXPECT_EQ(sl_proto::FrameSize(sl_proto::kFbCalibAck), 16u);
}
