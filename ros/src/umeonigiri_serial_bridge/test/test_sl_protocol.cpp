#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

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

namespace {

uint16_t ReadU16Le(const uint8_t* p) {
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

int16_t ReadI16Le(const uint8_t* p) { return static_cast<int16_t>(ReadU16Le(p)); }

uint32_t ReadU32Le(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

uint8_t PayloadByte(const uint8_t* frame, size_t payload_off) { return frame[4 + payload_off]; }

sl_proto::DebugStateFeedback MakeDebugFixture() {
  sl_proto::DebugStateFeedback fb;
  sl_proto::DebugChannel& c0 = fb.ch[0];
  c0.vel_cmd_rps_x100 = 111;
  c0.vel_obs_rps_x100 = -222;
  c0.vq_mv = 3333;
  c0.vd_mv = -4444;
  c0.iq_cmd_ma = 555;
  c0.id_cmd_ma = -666;
  c0.iq_ma = 777;
  c0.id_ma = -888;
  c0.ilim_ma = 1234;
  c0.peak_ma = 2345;
  c0.integrator_ma = -3456;
  c0.outer_trim_rps_x100 = 456;
  c0.phase_err_cdeg = -5678;
  c0.as5600_raw = 4000;
  c0.flux_permille = 987;
  c0.disturb_d_mv = -123;
  c0.theta_flux_cdeg = 35999;
  c0.state = 5;
  c0.flags = 0xA5;
  c0.resync_count = 7;
  c0.fault_reason = 2;
  sl_proto::DebugChannel& c1 = fb.ch[1];
  c1.vel_cmd_rps_x100 = -111;
  c1.vel_obs_rps_x100 = 222;
  c1.vq_mv = -3333;
  c1.iq_ma = -777;
  c1.ilim_ma = 4321;
  c1.peak_ma = 5432;
  c1.phase_err_cdeg = 5678;
  c1.as5600_raw = 123;
  c1.flux_permille = 111;
  c1.theta_flux_cdeg = 18000;
  c1.state = 3;
  c1.flags = 0x3C;
  c1.resync_count = 9;
  c1.fault_reason = 1;
  fb.uptime_ms = 0x01020304u;
  fb.loop_foc_hz_x10 = 12345;
  fb.rx_crc_err = 678;
  fb.tx_drop = 9;
  fb.guard_tripped = 1;
  fb.fault_code = 3;
  const uint16_t stats[6] = {1, 2, 3, 4, 5, 6};
  for (size_t i = 0; i < 6; ++i) fb.as5600_stats[i] = stats[i];
  return fb;
}

void ExpectDebugChannelEq(const sl_proto::DebugChannel& a, const sl_proto::DebugChannel& b) {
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

sl_proto::DualStateFeedback MakeDualFixture() {
  sl_proto::DualStateFeedback fb;
  fb.m0.wheel_mrad = 4321;
  fb.m0.vel_rps_x100 = 321;
  fb.m0.iq_ma = 654;
  fb.m0.id_ma = -98;
  fb.m0.st_flags = 0x07;
  fb.m1 = fb.m0;
  fb.m1.wheel_mrad = -4321;
  fb.vin_mv = 12000;
  fb.ibus_ma = 1500;
  fb.thermal_pct = 11;
  fb.fault_code = 0;
  fb.rx_crc_err = 4;
  return fb;
}

}  // namespace

TEST(SlProtocol, DebugFrameConstants) {
  EXPECT_EQ(sl_proto::kFbDebug, 0x84);
  EXPECT_EQ(sl_proto::kPayloadDebug, 100u);
  EXPECT_EQ(sl_proto::PayloadSize(sl_proto::kFbDebug), 100u);
  EXPECT_EQ(sl_proto::FrameSize(sl_proto::kFbDebug), 105u);
  EXPECT_EQ(sl_proto::kMaxPayloadSize, 100u);
  EXPECT_EQ(sl_proto::kMaxFrameSize, 105u);
  EXPECT_EQ(sl_proto::FrameSize(sl_proto::kFbDualState), 34u);
  EXPECT_EQ(sl_proto::PayloadSize(sl_proto::kFbDualState), 29u);
  EXPECT_EQ(sl_proto::PayloadSize(sl_proto::kCmdDualVel), 5u);
}

TEST(SlProtocol, DebugByteLayout) {
  const auto fb = MakeDebugFixture();
  uint8_t buf[sl_proto::kMaxFrameSize];
  const auto n = sl_proto::EncodeDebugState(buf, sizeof(buf), 0x2A, fb);
  ASSERT_EQ(n, 105u);
  EXPECT_EQ(buf[0], 0xAA);
  EXPECT_EQ(buf[1], 0x55);
  EXPECT_EQ(buf[2], sl_proto::kFbDebug);
  EXPECT_EQ(buf[3], 0x2A);
  EXPECT_TRUE(sl_proto::CheckChecksum(buf, n));
  // Channel 0 at payload offset 0.
  EXPECT_EQ(ReadI16Le(&buf[4 + 0]), 111);
  EXPECT_EQ(ReadI16Le(&buf[4 + 2]), -222);
  EXPECT_EQ(ReadI16Le(&buf[4 + 4]), 3333);
  EXPECT_EQ(ReadI16Le(&buf[4 + 6]), -4444);
  EXPECT_EQ(ReadI16Le(&buf[4 + 8]), 555);
  EXPECT_EQ(ReadI16Le(&buf[4 + 10]), -666);
  EXPECT_EQ(ReadI16Le(&buf[4 + 12]), 777);
  EXPECT_EQ(ReadI16Le(&buf[4 + 14]), -888);
  EXPECT_EQ(ReadU16Le(&buf[4 + 16]), 1234);
  EXPECT_EQ(ReadU16Le(&buf[4 + 18]), 2345);
  EXPECT_EQ(ReadI16Le(&buf[4 + 20]), -3456);
  EXPECT_EQ(ReadI16Le(&buf[4 + 22]), 456);
  EXPECT_EQ(ReadI16Le(&buf[4 + 24]), -5678);
  EXPECT_EQ(ReadU16Le(&buf[4 + 26]), 4000);
  EXPECT_EQ(ReadU16Le(&buf[4 + 28]), 987);
  EXPECT_EQ(ReadI16Le(&buf[4 + 30]), -123);
  EXPECT_EQ(ReadU16Le(&buf[4 + 32]), 35999);
  EXPECT_EQ(PayloadByte(buf, 34), 5);
  EXPECT_EQ(PayloadByte(buf, 35), 0xA5);
  EXPECT_EQ(PayloadByte(buf, 36), 7);
  EXPECT_EQ(PayloadByte(buf, 37), 2);
  // Channel 1 at payload offset 38.
  EXPECT_EQ(ReadI16Le(&buf[4 + 38 + 0]), -111);
  EXPECT_EQ(ReadI16Le(&buf[4 + 38 + 2]), 222);
  EXPECT_EQ(ReadI16Le(&buf[4 + 38 + 4]), -3333);
  EXPECT_EQ(ReadI16Le(&buf[4 + 38 + 12]), -777);
  EXPECT_EQ(ReadU16Le(&buf[4 + 38 + 16]), 4321);
  EXPECT_EQ(ReadU16Le(&buf[4 + 38 + 18]), 5432);
  EXPECT_EQ(ReadI16Le(&buf[4 + 38 + 24]), 5678);
  EXPECT_EQ(ReadU16Le(&buf[4 + 38 + 26]), 123);
  EXPECT_EQ(ReadU16Le(&buf[4 + 38 + 28]), 111);
  EXPECT_EQ(ReadU16Le(&buf[4 + 38 + 32]), 18000);
  EXPECT_EQ(PayloadByte(buf, 38 + 34), 3);
  EXPECT_EQ(PayloadByte(buf, 38 + 35), 0x3C);
  EXPECT_EQ(PayloadByte(buf, 38 + 36), 9);
  EXPECT_EQ(PayloadByte(buf, 38 + 37), 1);
  // Board section at payload offsets 76..99.
  EXPECT_EQ(ReadU32Le(&buf[4 + 76]), 0x01020304u);
  EXPECT_EQ(ReadU16Le(&buf[4 + 80]), 12345);
  EXPECT_EQ(ReadU16Le(&buf[4 + 82]), 678);
  EXPECT_EQ(ReadU16Le(&buf[4 + 84]), 9);
  EXPECT_EQ(PayloadByte(buf, 86), 1);
  EXPECT_EQ(PayloadByte(buf, 87), 3);
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_EQ(ReadU16Le(&buf[4 + 88 + 2 * i]), static_cast<uint16_t>(i + 1));
  }
}

TEST(SlProtocol, DebugRoundtripMixedSeqZeroAnd255) {
  const auto fb = MakeDebugFixture();
  for (uint8_t seq : {static_cast<uint8_t>(0), static_cast<uint8_t>(255)}) {
    uint8_t buf[sl_proto::kMaxFrameSize];
    const auto n = sl_proto::EncodeDebugState(buf, sizeof(buf), seq, fb);
    ASSERT_EQ(n, 105u);
    EXPECT_EQ(buf[3], seq);
    sl_proto::Frame f;
    ASSERT_TRUE(sl_proto::ParseFrame(buf, n, &f));
    EXPECT_EQ(f.type, sl_proto::kFbDebug);
    EXPECT_EQ(f.seq, seq);
    EXPECT_EQ(f.payloadSize, sl_proto::kPayloadDebug);
    sl_proto::DebugStateFeedback out;
    ASSERT_TRUE(sl_proto::DecodeDebugState(f, &out));
    ExpectDebugChannelEq(out.ch[0], fb.ch[0]);
    ExpectDebugChannelEq(out.ch[1], fb.ch[1]);
    EXPECT_EQ(out.uptime_ms, fb.uptime_ms);
    EXPECT_EQ(out.loop_foc_hz_x10, fb.loop_foc_hz_x10);
    EXPECT_EQ(out.rx_crc_err, fb.rx_crc_err);
    EXPECT_EQ(out.tx_drop, fb.tx_drop);
    EXPECT_EQ(out.guard_tripped, fb.guard_tripped);
    EXPECT_EQ(out.fault_code, fb.fault_code);
    for (size_t i = 0; i < 6; ++i) EXPECT_EQ(out.as5600_stats[i], fb.as5600_stats[i]);
  }
}

TEST(SlProtocol, DebugAllZeroRoundtrip) {
  sl_proto::DebugStateFeedback fb;
  uint8_t buf[sl_proto::kMaxFrameSize];
  const auto n = sl_proto::EncodeDebugState(buf, sizeof(buf), 17, fb);
  ASSERT_EQ(n, 105u);
  for (size_t i = 4; i < 104; ++i) EXPECT_EQ(buf[i], 0);
  sl_proto::Frame f;
  ASSERT_TRUE(sl_proto::ParseFrame(buf, n, &f));
  sl_proto::DebugStateFeedback out;
  out.uptime_ms = 0xFFFFFFFFu;
  ASSERT_TRUE(sl_proto::DecodeDebugState(f, &out));
  ExpectDebugChannelEq(out.ch[0], fb.ch[0]);
  ExpectDebugChannelEq(out.ch[1], fb.ch[1]);
  EXPECT_EQ(out.uptime_ms, 0u);
  EXPECT_EQ(out.loop_foc_hz_x10, 0);
  EXPECT_EQ(out.as5600_stats[0], 0);
}

TEST(SlProtocol, DebugAllOnesRoundtrip) {
  uint8_t raw[105];
  raw[0] = sl_proto::kHeader0;
  raw[1] = sl_proto::kHeader1;
  raw[2] = sl_proto::kFbDebug;
  raw[3] = 0xAB;
  std::memset(&raw[4], 0xFF, sl_proto::kPayloadDebug);
  raw[104] = sl_proto::Crc8Maxim(&raw[2], 105 - 3);
  sl_proto::Frame f;
  ASSERT_TRUE(sl_proto::ParseFrame(raw, sizeof(raw), &f));
  sl_proto::DebugStateFeedback out;
  ASSERT_TRUE(sl_proto::DecodeDebugState(f, &out));
  EXPECT_EQ(out.ch[0].vel_cmd_rps_x100, -1);
  EXPECT_EQ(out.ch[0].vq_mv, -1);
  EXPECT_EQ(out.ch[0].ilim_ma, 65535);
  EXPECT_EQ(out.ch[0].theta_flux_cdeg, 65535);
  EXPECT_EQ(out.ch[0].state, 0xFF);
  EXPECT_EQ(out.ch[1].fault_reason, 0xFF);
  EXPECT_EQ(out.uptime_ms, 0xFFFFFFFFu);
  EXPECT_EQ(out.loop_foc_hz_x10, 65535);
  EXPECT_EQ(out.rx_crc_err, 65535);
  EXPECT_EQ(out.tx_drop, 65535);
  EXPECT_EQ(out.guard_tripped, 0xFF);
  EXPECT_EQ(out.fault_code, 0xFF);
  EXPECT_EQ(out.as5600_stats[5], 65535);
  uint8_t rebuf[sl_proto::kMaxFrameSize];
  ASSERT_EQ(sl_proto::EncodeDebugState(rebuf, sizeof(rebuf), 0xAB, out), 105u);
  EXPECT_EQ(std::memcmp(rebuf, raw, 105), 0);
}

TEST(SlProtocol, EncodeDebugStateRejectsBadArgs) {
  const auto fb = MakeDebugFixture();
  EXPECT_EQ(sl_proto::EncodeDebugState(nullptr, 105, 0, fb), 0u);
  uint8_t buf[107];
  std::memset(buf, 0x5A, sizeof(buf));
  EXPECT_EQ(sl_proto::EncodeDebugState(buf, 104, 0, fb), 0u);
  EXPECT_EQ(buf[0], 0x5A);
  EXPECT_EQ(buf[103], 0x5A);
  EXPECT_EQ(buf[104], 0x5A);
  EXPECT_EQ(buf[105], 0x5A);
  EXPECT_EQ(sl_proto::EncodeDebugState(buf, 105, 0, fb), 105u);
  EXPECT_EQ(buf[105], 0x5A);
  EXPECT_EQ(buf[106], 0x5A);
}

TEST(SlProtocol, DecodeDebugStateRejectsWithoutTouchingOut) {
  sl_proto::DebugStateFeedback out;
  out.ch[0].vq_mv = 1234;
  out.uptime_ms = 0xDEADBEEFu;
  out.as5600_stats[0] = 42;
  sl_proto::Frame wrong_type;
  wrong_type.type = sl_proto::kFbDualState;
  wrong_type.payloadSize = sl_proto::kPayloadDebug;
  EXPECT_FALSE(sl_proto::DecodeDebugState(wrong_type, &out));
  EXPECT_EQ(out.ch[0].vq_mv, 1234);
  EXPECT_EQ(out.uptime_ms, 0xDEADBEEFu);
  EXPECT_EQ(out.as5600_stats[0], 42);
  sl_proto::Frame wrong_size;
  wrong_size.type = sl_proto::kFbDebug;
  wrong_size.payloadSize = sl_proto::kPayloadDualState;
  EXPECT_FALSE(sl_proto::DecodeDebugState(wrong_size, &out));
  EXPECT_EQ(out.ch[0].vq_mv, 1234);
  EXPECT_EQ(out.uptime_ms, 0xDEADBEEFu);
  const auto fb = MakeDebugFixture();
  uint8_t buf[sl_proto::kMaxFrameSize];
  ASSERT_EQ(sl_proto::EncodeDebugState(buf, sizeof(buf), 1, fb), 105u);
  sl_proto::Frame f;
  ASSERT_TRUE(sl_proto::ParseFrame(buf, 105, &f));
  EXPECT_FALSE(sl_proto::DecodeDebugState(f, nullptr));
}

TEST(SlProtocol, ScalingHelpersSaturate) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  EXPECT_EQ(sl_proto::roundToI16Saturated(0.0f), 0);
  EXPECT_EQ(sl_proto::roundToI16Saturated(32767.4f), 32767);
  EXPECT_EQ(sl_proto::roundToI16Saturated(32767.6f), 32767);
  EXPECT_EQ(sl_proto::roundToI16Saturated(40000.0f), 32767);
  EXPECT_EQ(sl_proto::roundToI16Saturated(-40000.0f), -32768);
  EXPECT_EQ(sl_proto::roundToI16Saturated(-32768.6f), -32768);
  EXPECT_EQ(sl_proto::roundToI16Saturated(12.5f), 13);
  EXPECT_EQ(sl_proto::roundToI16Saturated(-12.5f), -13);
  EXPECT_EQ(sl_proto::roundToI16Saturated(nan), 0);
  EXPECT_EQ(sl_proto::roundToI16Saturated(inf), 0);
  EXPECT_EQ(sl_proto::roundToI16Saturated(-inf), 0);
  EXPECT_EQ(sl_proto::roundToU16Saturated(-1.0f), 0);
  EXPECT_EQ(sl_proto::roundToU16Saturated(0.0f), 0);
  EXPECT_EQ(sl_proto::roundToU16Saturated(65535.4f), 65535);
  EXPECT_EQ(sl_proto::roundToU16Saturated(65534.6f), 65535);
  EXPECT_EQ(sl_proto::roundToU16Saturated(70000.0f), 65535);
  EXPECT_EQ(sl_proto::roundToU16Saturated(12.5f), 13);
  EXPECT_EQ(sl_proto::roundToU16Saturated(nan), 0);
  EXPECT_EQ(sl_proto::roundToU16Saturated(inf), 0);
  EXPECT_EQ(sl_proto::roundToU16Saturated(-inf), 0);
}

TEST(SlProtocol, DebugCorruptCrcRejected) {
  const auto fb = MakeDebugFixture();
  uint8_t buf[sl_proto::kMaxFrameSize];
  const auto n = sl_proto::EncodeDebugState(buf, sizeof(buf), 3, fb);
  ASSERT_EQ(n, 105u);
  buf[n - 1] ^= 0xFF;
  sl_proto::Frame f;
  EXPECT_FALSE(sl_proto::ParseFrame(buf, n, &f));
  const auto n2 = sl_proto::EncodeDebugState(buf, sizeof(buf), 3, fb);
  ASSERT_EQ(n2, 105u);
  buf[10] ^= 0x01;
  EXPECT_FALSE(sl_proto::ParseFrame(buf, n2, &f));
}

TEST(SlProtocol, StreamDecoderInterleavedDualDebugFaultDual) {
  const auto dual = MakeDualFixture();
  const auto debug_fb = MakeDebugFixture();
  sl_proto::FaultEvent ev;
  ev.ch = 1;
  ev.fault_code = 4;
  ev.peak_ma = 900;
  ev.vin_mv = 11000;
  ev.uptime_ms = 123456;
  uint8_t dual1[sl_proto::kMaxFrameSize];
  uint8_t debug_buf[sl_proto::kMaxFrameSize];
  uint8_t fault_buf[sl_proto::kMaxFrameSize];
  uint8_t dual2[sl_proto::kMaxFrameSize];
  ASSERT_EQ(sl_proto::EncodeDualState(dual1, sizeof(dual1), 1, dual), 34u);
  ASSERT_EQ(sl_proto::EncodeDebugState(debug_buf, sizeof(debug_buf), 2, debug_fb), 105u);
  ASSERT_EQ(sl_proto::EncodeFaultEvent(fault_buf, sizeof(fault_buf), 3, ev), 15u);
  ASSERT_EQ(sl_proto::EncodeDualState(dual2, sizeof(dual2), 4, dual), 34u);
  sl_proto::StreamDecoder dec;
  std::vector<sl_proto::Frame> frames;
  auto feed = [&](const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
      sl_proto::Frame f;
      if (dec.feedByte(data[i], &f)) frames.push_back(f);
    }
  };
  feed(dual1, 34);
  feed(debug_buf, 105);
  feed(fault_buf, 15);
  feed(dual2, 34);
  ASSERT_EQ(frames.size(), 4u);
  EXPECT_EQ(dec.errorCount(), 0u);
  EXPECT_EQ(frames[0].type, sl_proto::kFbDualState);
  EXPECT_EQ(frames[1].type, sl_proto::kFbDebug);
  EXPECT_EQ(frames[2].type, sl_proto::kFbFaultEvent);
  EXPECT_EQ(frames[3].type, sl_proto::kFbDualState);
  EXPECT_EQ(frames[0].seq, 1);
  EXPECT_EQ(frames[1].seq, 2);
  EXPECT_EQ(frames[2].seq, 3);
  EXPECT_EQ(frames[3].seq, 4);
  sl_proto::DebugStateFeedback debug_out;
  ASSERT_TRUE(sl_proto::DecodeDebugState(frames[1], &debug_out));
  ExpectDebugChannelEq(debug_out.ch[0], debug_fb.ch[0]);
  EXPECT_EQ(debug_out.uptime_ms, debug_fb.uptime_ms);
  sl_proto::FaultEvent fault_out;
  ASSERT_TRUE(sl_proto::DecodeFaultEvent(frames[2], &fault_out));
  EXPECT_EQ(fault_out.ch, 1);
  EXPECT_EQ(fault_out.fault_code, 4);
  EXPECT_EQ(fault_out.peak_ma, 900);
  EXPECT_EQ(fault_out.vin_mv, 11000);
  EXPECT_EQ(fault_out.uptime_ms, 123456u);
  sl_proto::DualStateFeedback dual_out;
  ASSERT_TRUE(sl_proto::DecodeDualState(frames[3], &dual_out));
  EXPECT_EQ(dual_out.m0.wheel_mrad, dual.m0.wheel_mrad);
  EXPECT_EQ(dual_out.m1.wheel_mrad, dual.m1.wheel_mrad);
  EXPECT_EQ(dual_out.vin_mv, dual.vin_mv);
}

TEST(SlProtocol, StreamDecoderResyncsAfterCorruptDebug) {
  const auto dual = MakeDualFixture();
  const auto debug_fb = MakeDebugFixture();
  uint8_t dual1[sl_proto::kMaxFrameSize];
  uint8_t debug_buf[sl_proto::kMaxFrameSize];
  uint8_t dual2[sl_proto::kMaxFrameSize];
  ASSERT_EQ(sl_proto::EncodeDualState(dual1, sizeof(dual1), 9, dual), 34u);
  ASSERT_EQ(sl_proto::EncodeDebugState(debug_buf, sizeof(debug_buf), 10, debug_fb), 105u);
  ASSERT_EQ(sl_proto::EncodeDualState(dual2, sizeof(dual2), 11, dual), 34u);
  debug_buf[10] ^= 0x01;  // Single-bit payload corruption must fail CRC and resync.
  sl_proto::StreamDecoder dec;
  std::vector<sl_proto::Frame> frames;
  auto feed = [&](const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
      sl_proto::Frame f;
      if (dec.feedByte(data[i], &f)) frames.push_back(f);
    }
  };
  feed(dual1, 34);
  feed(debug_buf, 105);
  feed(dual2, 34);
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_GT(dec.errorCount(), 0u);
  EXPECT_EQ(frames[0].type, sl_proto::kFbDualState);
  EXPECT_EQ(frames[0].seq, 9);
  EXPECT_EQ(frames[1].type, sl_proto::kFbDualState);
  EXPECT_EQ(frames[1].seq, 11);
  sl_proto::DualStateFeedback out;
  ASSERT_TRUE(sl_proto::DecodeDualState(frames[1], &out));
  EXPECT_EQ(out.m0.wheel_mrad, dual.m0.wheel_mrad);
  EXPECT_EQ(out.m0.vel_rps_x100, dual.m0.vel_rps_x100);
  EXPECT_EQ(out.vin_mv, dual.vin_mv);
  EXPECT_EQ(out.rx_crc_err, dual.rx_crc_err);
}
