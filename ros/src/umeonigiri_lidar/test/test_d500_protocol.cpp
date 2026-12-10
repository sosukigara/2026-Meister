// SPDX-License-Identifier: MIT
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "umeonigiri_lidar/d500_protocol.hpp"

namespace umeonigiri_lidar {
namespace {

std::array<uint8_t, kD500PacketSize> BuildPacket(
    uint16_t speed_dps,
    uint16_t start_angle_raw,
    uint16_t end_angle_raw,
    uint16_t timestamp_ms,
    uint16_t base_dist_mm = 1500,
    uint8_t base_intensity = 200) {
  std::array<uint8_t, kD500PacketSize> pkt{};
  pkt[0] = kD500Header;
  pkt[1] = kD500VerLen;
  pkt[2] = static_cast<uint8_t>(speed_dps & 0xFF);
  pkt[3] = static_cast<uint8_t>((speed_dps >> 8) & 0xFF);
  pkt[4] = static_cast<uint8_t>(start_angle_raw & 0xFF);
  pkt[5] = static_cast<uint8_t>((start_angle_raw >> 8) & 0xFF);
  for (int i = 0; i < kD500PointsPerPacket; ++i) {
    const std::size_t off = 6 + static_cast<std::size_t>(i) * 3;
    const uint16_t d = static_cast<uint16_t>(base_dist_mm + i * 10);
    pkt[off] = static_cast<uint8_t>(d & 0xFF);
    pkt[off + 1] = static_cast<uint8_t>((d >> 8) & 0xFF);
    pkt[off + 2] = static_cast<uint8_t>(base_intensity + i);
  }
  pkt[42] = static_cast<uint8_t>(end_angle_raw & 0xFF);
  pkt[43] = static_cast<uint8_t>((end_angle_raw >> 8) & 0xFF);
  pkt[44] = static_cast<uint8_t>(timestamp_ms & 0xFF);
  pkt[45] = static_cast<uint8_t>((timestamp_ms >> 8) & 0xFF);
  pkt[46] = ComputeD500Crc8(pkt.data(), kD500PacketSize - 1);
  return pkt;
}

TEST(D500ProtocolTest, DecodesValidPacketAndInterpolatesWrapAngles) {
  // Wraps across 360 deg: 355.00 deg -> 5.00 deg (span = 10.00 deg).
  const auto pkt = BuildPacket(3600, 35500, 500, 1234, 2000, 180);
  D500Frame frame{};
  ASSERT_TRUE(DecodeD500Packet(pkt.data(), pkt.size(), frame));
  EXPECT_EQ(frame.speed_dps, 3600U);
  EXPECT_EQ(frame.timestamp_ms, 1234U);
  EXPECT_EQ(frame.points[0].distance_mm, 2000U);
  EXPECT_EQ(frame.points[0].intensity, 180U);
  EXPECT_NEAR(frame.points[0].angle_deg, 355.0, 1e-6);
  EXPECT_NEAR(frame.points[11].angle_deg, 5.0, 1e-6);
  for (const auto& pt : frame.points) {
    EXPECT_GE(pt.angle_deg, 0.0);
    EXPECT_LT(pt.angle_deg, 360.0);
  }
}

TEST(D500ProtocolTest, RejectsBadCrcOutOfRangeAngleAndImplausibleSpan) {
  D500Frame frame{};

  auto bad_crc = BuildPacket(3600, 1000, 2000, 10);
  bad_crc[46] ^= 0x01;
  EXPECT_FALSE(DecodeD500Packet(bad_crc.data(), bad_crc.size(), frame));

  const auto bad_angle = BuildPacket(3600, 36000, 36500, 10);
  EXPECT_FALSE(DecodeD500Packet(bad_angle.data(), bad_angle.size(), frame));

  // 45 deg span exceeds kD500MaxPacketSpanDeg (30 deg).
  const auto wide_span = BuildPacket(3600, 1000, 5500, 10);
  EXPECT_FALSE(DecodeD500Packet(wide_span.data(), wide_span.size(), frame));

  EXPECT_FALSE(DecodeD500Packet(nullptr, kD500PacketSize, frame));
  EXPECT_FALSE(DecodeD500Packet(bad_crc.data(), kD500PacketSize - 1, frame));
}

TEST(D500ProtocolTest, ResyncsAcrossNoiseCorruptedHeaderAndSplitReads) {
  const auto pkt1 = BuildPacket(3600, 1000, 2100, 100, 1200, 100);
  const auto pkt2 = BuildPacket(3600, 2200, 3300, 110, 2400, 150);

  std::vector<uint8_t> rx;
  std::size_t head = 0;

  // Leading garbage + false sync bytes + corrupted packet + valid pkt1 + first half of pkt2.
  rx.insert(rx.end(), {0xAA, 0x54, 0x00, 0x54, 0x2C, 0xFF, 0xFF});
  auto corrupted = pkt1;
  corrupted[10] ^= 0xFF;
  rx.insert(rx.end(), corrupted.begin(), corrupted.end());
  rx.insert(rx.end(), pkt1.begin(), pkt1.end());
  rx.insert(rx.end(), pkt2.begin(), pkt2.begin() + 20);

  std::vector<D500Frame> frames;
  const std::size_t n1 = ExtractD500Packets(rx, head, [&](const D500Frame& f) {
    frames.push_back(f);
  });
  EXPECT_EQ(n1, 1U);
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_EQ(frames[0].start_angle_raw, 1000U);

  // Feed remaining bytes of pkt2.
  rx.insert(rx.end(), pkt2.begin() + 20, pkt2.end());
  const std::size_t n2 = ExtractD500Packets(rx, head, [&](const D500Frame& f) {
    frames.push_back(f);
  });
  EXPECT_EQ(n2, 1U);
  ASSERT_EQ(frames.size(), 2U);
  EXPECT_EQ(frames[1].start_angle_raw, 2200U);
  EXPECT_EQ(rx.size(), 0U);
  EXPECT_EQ(head, 0U);
}

TEST(D500ProtocolTest, ScanTimeWrapAndBinIndexEdgeCases) {
  EXPECT_TRUE(IsScanWrap(359.0, 1.0));
  EXPECT_FALSE(IsScanWrap(180.0, 185.0));
  EXPECT_FALSE(IsScanWrap(269.0, 10.0));

  EXPECT_NEAR(ComputeScanTimeSec(3600, 8.0), 0.1, 1e-9);
  EXPECT_NEAR(ComputeScanTimeSec(0, 8.0), 0.125, 1e-9);
  EXPECT_NEAR(ComputeScanTimeSec(50, 8.0), 0.125, 1e-9);  // 7.2s out of [0.02, 2.0]
  EXPECT_NEAR(ComputeScanTimeSec(0, std::numeric_limits<double>::quiet_NaN()), 0.1, 1e-9);

  EXPECT_EQ(ComputeScanBinIndex(0.0, 360), 180);
  EXPECT_EQ(ComputeScanBinIndex(-180.0, 360), 0);
  EXPECT_EQ(ComputeScanBinIndex(180.0, 360), 0);
  EXPECT_EQ(ComputeScanBinIndex(std::numeric_limits<double>::quiet_NaN(), 360), -1);
  EXPECT_EQ(ComputeScanBinIndex(0.0, 0), -1);
}

}  // namespace
}  // namespace umeonigiri_lidar
