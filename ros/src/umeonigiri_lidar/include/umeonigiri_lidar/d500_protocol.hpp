// SPDX-License-Identifier: MIT
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace umeonigiri_lidar {

inline constexpr uint8_t kD500Header = 0x54;
inline constexpr uint8_t kD500VerLen = 0x2C;
inline constexpr int kD500PointsPerPacket = 12;
inline constexpr std::size_t kD500PacketSize = 47;
inline constexpr uint16_t kD500MaxAngleRaw = 36000;
inline constexpr double kD500MaxPacketSpanDeg = 30.0;

constexpr std::array<uint8_t, 256> BuildD500Crc8Table() noexcept {
  std::array<uint8_t, 256> table{};
  for (int i = 0; i < 256; ++i) {
    uint8_t crc = static_cast<uint8_t>(i);
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x4D)
                         : static_cast<uint8_t>(crc << 1);
    }
    table[static_cast<std::size_t>(i)] = crc;
  }
  return table;
}

inline constexpr std::array<uint8_t, 256> kD500Crc8Table = BuildD500Crc8Table();

inline uint16_t ReadU16LE(const uint8_t* data, std::size_t index) noexcept {
  return static_cast<uint16_t>(data[index]) |
         static_cast<uint16_t>(static_cast<uint16_t>(data[index + 1]) << 8);
}

inline uint8_t ComputeD500Crc8(const uint8_t* data, std::size_t length) noexcept {
  uint8_t crc = 0x00;
  for (std::size_t i = 0; i < length; ++i) {
    crc = kD500Crc8Table[crc ^ data[i]];
  }
  return crc;
}

struct D500Point {
  uint16_t distance_mm = 0;
  uint8_t intensity = 0;
  double angle_deg = 0.0;
};

struct D500Frame {
  uint16_t speed_dps = 0;
  uint16_t start_angle_raw = 0;
  uint16_t end_angle_raw = 0;
  uint16_t timestamp_ms = 0;
  std::array<D500Point, kD500PointsPerPacket> points{};
};

/// Decode and validate a single 47-byte LDLiDAR D500 packet.
inline bool DecodeD500Packet(const uint8_t* packet, std::size_t len, D500Frame& out) noexcept {
  if (packet == nullptr || len < kD500PacketSize) {
    return false;
  }
  if (packet[0] != kD500Header || packet[1] != kD500VerLen) {
    return false;
  }
  if (ComputeD500Crc8(packet, kD500PacketSize - 1) != packet[kD500PacketSize - 1]) {
    return false;
  }

  const uint16_t start_angle_raw = ReadU16LE(packet, 4);
  const uint16_t end_angle_raw = ReadU16LE(packet, 42);
  if (start_angle_raw >= kD500MaxAngleRaw || end_angle_raw >= kD500MaxAngleRaw) {
    return false;
  }

  const double start_angle_deg = static_cast<double>(start_angle_raw) * 0.01;
  const double end_angle_deg = static_cast<double>(end_angle_raw) * 0.01;
  double diff = end_angle_deg - start_angle_deg;
  if (diff < 0.0) {
    diff += 360.0;
  }
  // Reject implausible angle spans from rare CRC8 false positives.
  if (diff > kD500MaxPacketSpanDeg) {
    return false;
  }

  out.speed_dps = ReadU16LE(packet, 2);
  out.start_angle_raw = start_angle_raw;
  out.end_angle_raw = end_angle_raw;
  out.timestamp_ms = ReadU16LE(packet, 44);

  const double step = diff / static_cast<double>(kD500PointsPerPacket - 1);
  for (int i = 0; i < kD500PointsPerPacket; ++i) {
    const std::size_t offset = 6 + static_cast<std::size_t>(i) * 3;
    double angle_deg = start_angle_deg + step * static_cast<double>(i);
    if (angle_deg >= 360.0) {
      angle_deg -= 360.0;
    }
    out.points[static_cast<std::size_t>(i)] = D500Point{
        ReadU16LE(packet, offset),
        packet[offset + 2],
        angle_deg,
    };
  }
  return true;
}

inline void CompactRxBufferIfNeeded(std::vector<uint8_t>& rx_buffer, std::size_t& rx_head) noexcept {
  if (rx_head >= rx_buffer.size()) {
    rx_buffer.clear();
    rx_head = 0;
  } else if (rx_head >= 512 && rx_head * 2 >= rx_buffer.size()) {
    const std::size_t rem = rx_buffer.size() - rx_head;
    std::memmove(rx_buffer.data(), rx_buffer.data() + rx_head, rem);
    rx_buffer.resize(rem);
    rx_head = 0;
  }
}

/// Parse all complete valid packets in rx_buffer[rx_head..), skipping noise and bad CRCs.
template <typename Callback>
std::size_t ExtractD500Packets(
    std::vector<uint8_t>& rx_buffer,
    std::size_t& rx_head,
    Callback&& on_frame) {
  std::size_t decoded_count = 0;
  D500Frame frame{};

  while (rx_head <= rx_buffer.size() && rx_buffer.size() - rx_head >= kD500PacketSize) {
    const uint8_t* ptr = rx_buffer.data() + rx_head;
    const std::size_t avail = rx_buffer.size() - rx_head;

    std::size_t offset = 0;
    while (offset + 1 < avail &&
           !(ptr[offset] == kD500Header && ptr[offset + 1] == kD500VerLen)) {
      ++offset;
    }
    rx_head += offset;

    if (rx_buffer.size() - rx_head < kD500PacketSize) {
      break;
    }

    const uint8_t* packet = rx_buffer.data() + rx_head;
    if (packet[0] != kD500Header || packet[1] != kD500VerLen) {
      ++rx_head;
      continue;
    }

    if (ComputeD500Crc8(packet, kD500PacketSize - 1) != packet[kD500PacketSize - 1]) {
      ++rx_head;
      continue;
    }

    if (DecodeD500Packet(packet, kD500PacketSize, frame)) {
      on_frame(frame);
      ++decoded_count;
      rx_head += kD500PacketSize;
    } else {
      // CRC8 false-positive with invalid geometry; step 1 byte so a real packet inside is not skipped.
      ++rx_head;
    }
  }

  CompactRxBufferIfNeeded(rx_buffer, rx_head);
  return decoded_count;
}

inline bool IsScanWrap(double prev_angle_deg, double cur_angle_deg) noexcept {
  return prev_angle_deg > 270.0 && cur_angle_deg < 90.0;
}

inline double ComputeScanTimeSec(uint16_t speed_dps, double fallback_freq_hz) noexcept {
  const double safe_freq =
      (std::isfinite(fallback_freq_hz) && fallback_freq_hz > 0.0) ? fallback_freq_hz : 10.0;
  double scan_time_s = 1.0 / safe_freq;
  if (speed_dps > 0) {
    const double measured_s = 360.0 / static_cast<double>(speed_dps);
    if (measured_s >= 0.02 && measured_s <= 2.0) {
      scan_time_s = measured_s;
    }
  }
  return scan_time_s;
}

/// Map angle in degrees to a LaserScan bin index in [0, bins), or -1 on invalid input.
inline int ComputeScanBinIndex(double angle_deg, int bins) noexcept {
  if (!std::isfinite(angle_deg) || bins <= 0) {
    return -1;
  }
  double shifted_deg = std::fmod(angle_deg + 180.0, 360.0);
  if (shifted_deg < 0.0) {
    shifted_deg += 360.0;
  }
  const double scaled = shifted_deg * (static_cast<double>(bins) / 360.0);
  if (!std::isfinite(scaled)) {
    return -1;
  }
  const long rounded = std::lround(scaled);
  int index = static_cast<int>(rounded % static_cast<long>(bins));
  if (index < 0) {
    index += bins;
  }
  return (index >= 0 && index < bins) ? index : -1;
}

}  // namespace umeonigiri_lidar
