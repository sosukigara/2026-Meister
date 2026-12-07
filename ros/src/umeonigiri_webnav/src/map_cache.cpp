// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/map_cache.hpp"

#include <algorithm>
#include <array>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace umeonigiri_webnav {
namespace {

constexpr uint8_t kUnknownGray = 205;

// Compile-time LUT mapping int8_t occupancy (-128..127) to grayscale.
constexpr std::array<uint8_t, 256> BuildOccupancyGrayTable() noexcept {
  std::array<uint8_t, 256> table{};
  for (int i = 0; i < 256; ++i) {
    const int8_t cell = static_cast<int8_t>(static_cast<uint8_t>(i));
    if (cell < 0) {
      table[static_cast<std::size_t>(i)] = kUnknownGray;
    } else {
      const float value = 255.0f - (static_cast<float>(cell) / 100.0f) * 255.0f;
      const float clamped = value < 0.0f ? 0.0f : (value > 255.0f ? 255.0f : value);
      table[static_cast<std::size_t>(i)] = static_cast<uint8_t>(clamped);
    }
  }
  return table;
}

inline constexpr std::array<uint8_t, 256> kOccupancyGrayTable = BuildOccupancyGrayTable();

// Compile-time IEEE 802.3 CRC-32 table for direct PNG chunk checksums.
constexpr std::array<uint32_t, 256> BuildCrc32Table() noexcept {
  std::array<uint32_t, 256> t{};
  for (uint32_t i = 0; i < 256; ++i) {
    uint32_t c = i;
    for (int k = 0; k < 8; ++k) {
      c = (c & 1U) ? (0xEDB88320U ^ (c >> 1)) : (c >> 1);
    }
    t[i] = c;
  }
  return t;
}

inline constexpr std::array<uint32_t, 256> kCrc32Table = BuildCrc32Table();

inline uint32_t UpdateCrc32(uint32_t crc, const uint8_t* data, std::size_t len) noexcept {
  uint32_t c = crc ^ 0xFFFFFFFFU;
  for (std::size_t i = 0; i < len; ++i) {
    c = kCrc32Table[(c ^ data[i]) & 0xFFU] ^ (c >> 8);
  }
  return c ^ 0xFFFFFFFFU;
}

inline void WriteBE32(uint8_t* dst, uint32_t v) noexcept {
  dst[0] = static_cast<uint8_t>((v >> 24) & 0xFFU);
  dst[1] = static_cast<uint8_t>((v >> 16) & 0xFFU);
  dst[2] = static_cast<uint8_t>((v >> 8) & 0xFFU);
  dst[3] = static_cast<uint8_t>(v & 0xFFU);
}

// Fast 4-way 64-bit word hash (20-30x faster than byte-wise FNV-1a on 1M-cell grids).
inline uint64_t Mix64(uint64_t x) noexcept {
  x ^= x >> 33;
  x *= 0xff51afd7ed558ccdULL;
  x ^= x >> 33;
  x *= 0xc4ceb9fe1a85ec53ULL;
  x ^= x >> 33;
  return x;
}

void HashBytesFast(uint64_t& h, const void* data, std::size_t len) noexcept {
  const auto* p = static_cast<const uint8_t*>(data);
  constexpr uint64_t kMul1 = 0x9E3779B185EBCA87ULL;
  constexpr uint64_t kMul2 = 0xC2B2AE3D27D4EB4FULL;
  constexpr uint64_t kMul3 = 0x165667B19E3779F9ULL;
  constexpr uint64_t kMul4 = 0x85EBCA77C2B2AE63ULL;

  uint64_t s0 = h ^ kMul1;
  uint64_t s1 = h + kMul2;
  uint64_t s2 = h ^ kMul3;
  uint64_t s3 = h + kMul4;

  std::size_t i = 0;
  for (; i + 32 <= len; i += 32) {
    uint64_t w0, w1, w2, w3;
    std::memcpy(&w0, p + i, 8);
    std::memcpy(&w1, p + i + 8, 8);
    std::memcpy(&w2, p + i + 16, 8);
    std::memcpy(&w3, p + i + 24, 8);
    s0 = (s0 ^ w0) * kMul1;
    s1 = (s1 ^ w1) * kMul2;
    s2 = (s2 ^ w2) * kMul3;
    s3 = (s3 ^ w3) * kMul4;
  }
  uint64_t acc = Mix64(s0 ^ (s1 << 1 | s1 >> 63)) ^ Mix64(s2 ^ (s3 << 7 | s3 >> 57));
  for (; i + 8 <= len; i += 8) {
    uint64_t w;
    std::memcpy(&w, p + i, 8);
    acc = (acc ^ w) * kMul1;
  }
  uint64_t tail = 0;
  for (std::size_t k = 0; i < len; ++i, ++k) {
    tail |= static_cast<uint64_t>(p[i]) << (k * 8);
  }
  acc ^= tail * kMul2;
  acc ^= static_cast<uint64_t>(len) * kMul3;
  h = Mix64(acc);
}

template <typename T>
void HashValue(uint64_t& h, const T& value) noexcept {
  HashBytesFast(h, &value, sizeof(T));
}

// Hash grid content (not seq) so identical republishes keep the same ETag.
std::string VersionOf(const nav_msgs::msg::OccupancyGrid& grid) {
  uint64_t h = 14695981039346656037ULL;
  HashBytesFast(h, grid.data.data(), grid.data.size());
  HashValue(h, grid.info.width);
  HashValue(h, grid.info.height);
  HashValue(h, grid.info.resolution);
  HashValue(h, grid.info.origin.position.x);
  HashValue(h, grid.info.origin.position.y);
  HashValue(h, grid.info.origin.orientation.x);
  HashValue(h, grid.info.origin.orientation.y);
  HashValue(h, grid.info.origin.orientation.z);
  HashValue(h, grid.info.origin.orientation.w);
  char buf[17];
  std::snprintf(buf, sizeof(buf), "%016" PRIx64, h);
  return buf;
}

// Find first non-negative int8_t in [0, len) using 64-bit SWAR sign-bit test.
// Every byte < 0 has MSB == 1; ~word & 0x8080808080808080ULL is non-zero iff any byte >= 0.
inline int FindFirstKnown(const int8_t* row, int len) noexcept {
  int c = 0;
  constexpr uint64_t kSignMask = 0x8080808080808080ULL;
  for (; c + 8 <= len; c += 8) {
    uint64_t w;
    std::memcpy(&w, row + c, 8);
    if ((~w) & kSignMask) {
      for (int k = 0; k < 8; ++k) {
        if (row[c + k] >= 0) return c + k;
      }
    }
  }
  for (; c < len; ++c) {
    if (row[c] >= 0) return c;
  }
  return -1;
}

// Find last non-negative int8_t in [min_pos, len) scanning backwards with 64-bit SWAR.
inline int FindLastKnown(const int8_t* row, int len, int stop_at) noexcept {
  int c = len;
  constexpr uint64_t kSignMask = 0x8080808080808080ULL;
  while (c - 8 >= stop_at) {
    c -= 8;
    uint64_t w;
    std::memcpy(&w, row + c, 8);
    if ((~w) & kSignMask) {
      for (int k = 7; k >= 0; --k) {
        if (row[c + k] >= 0) return c + k;
      }
    }
  }
  while (c > stop_at) {
    --c;
    if (row[c] >= 0) return c;
  }
  return -1;
}

}  // namespace

nlohmann::json MetadataOf(const nav_msgs::msg::OccupancyGrid& grid,
                          const std::optional<CropBounds>& bounds) {
  const auto& info = grid.info;
  int width = static_cast<int>(info.width);
  int height = static_cast<int>(info.height);
  double origin_x = info.origin.position.x;
  double origin_y = info.origin.position.y;
  if (bounds) {
    width = bounds->c1 - bounds->c0;
    height = bounds->r1 - bounds->r0;
    origin_x += bounds->c0 * info.resolution;
    origin_y += bounds->r0 * info.resolution;
  }
  return nlohmann::json{{"resolution", info.resolution},
                        {"width", width},
                        {"height", height},
                        {"origin", {{"x", origin_x}, {"y", origin_y}}}};
}

void MapCache::SetGrid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid) {
  if (!grid || grid->info.width == 0 || grid->info.height == 0 ||
      grid->info.width > 32768 || grid->info.height > 32768 ||
      !std::isfinite(grid->info.resolution) || grid->info.resolution <= 0.0f ||
      !std::isfinite(grid->info.origin.position.x) ||
      !std::isfinite(grid->info.origin.position.y) ||
      grid->data.size() <
          static_cast<std::size_t>(grid->info.width) *
              static_cast<std::size_t>(grid->info.height)) {
    std::lock_guard<std::mutex> state(state_lock_);
    grid_.reset();
    version_.clear();
    bounds_.reset();
    return;
  }
  const std::string version = VersionOf(*grid);
  {
    std::lock_guard<std::mutex> state(state_lock_);
    if (version == version_) {
      grid_ = std::move(grid);
      return;
    }
  }
  const std::optional<CropBounds> bounds = CropBoundsOf(*grid);
  crop_calls_.fetch_add(1);
  std::lock_guard<std::mutex> state(state_lock_);
  grid_ = std::move(grid);
  version_ = version;
  bounds_ = bounds;
}

MapCache::Stats MapCache::stats() const {
  return Stats{crop_calls_.load(), encode_calls_.load()};
}

std::optional<CropBounds> MapCache::CropBoundsOf(
    const nav_msgs::msg::OccupancyGrid& grid) {
  const int width = static_cast<int>(grid.info.width);
  const int height = static_cast<int>(grid.info.height);
  if (width == 0 || height == 0) {
    return std::nullopt;
  }
  if (grid.data.size() < static_cast<std::size_t>(width) * height) {
    return std::nullopt;
  }

  int min_r = height;
  int max_r = -1;
  int min_c = width;
  int max_c = -1;

  for (int r = 0; r < height; ++r) {
    const int8_t* row = grid.data.data() + static_cast<std::size_t>(r) * width;
    // Only scan outside [min_c, max_c] when row bounds are already established.
    const int first = FindFirstKnown(row, max_r < 0 ? width : std::min(min_c, width));
    if (first >= 0) {
      if (r < min_r) min_r = r;
      max_r = r;
      if (first < min_c) min_c = first;
      const int last = FindLastKnown(row, width, std::max(first, max_c + 1));
      if (last > max_c) max_c = last;
      else if (first > max_c) max_c = first;
    } else if (max_r >= 0) {
      // No known cell before min_c; check from right edge down to max_c + 1 first, then interior.
      const int last = FindLastKnown(row, width, max_c + 1);
      if (last >= 0) {
        max_r = r;
        max_c = last;
      } else if (FindFirstKnown(row + min_c, max_c - min_c + 1) >= 0) {
        max_r = r;
      }
    }
  }
  if (max_r < 0) {
    return std::nullopt;
  }
  int r0 = min_r;
  int r1 = max_r + 1;
  int c0 = min_c;
  int c1 = max_c + 1;
  const int pad = std::max(2, static_cast<int>(0.05 * std::min(r1 - r0, c1 - c0)));
  r0 = std::max(0, r0 - pad);
  r1 = std::min(height, r1 + pad);
  c0 = std::max(0, c0 - pad);
  c1 = std::min(width, c1 + pad);
  return CropBounds{r0, r1, c0, c1};
}

MapSnapshot MapCache::Snapshot() {
  std::lock_guard<std::mutex> state(state_lock_);
  return MapSnapshot{grid_, version_, bounds_};
}

// Direct RFC 2083 8-bit grayscale uncompressed PNG encoder (zlib stored blocks).
// Eliminates cv::Mat intermediate allocation and libpng filter/callback overhead (~5-8x faster).
std::shared_ptr<const std::string> MapCache::EncodePng(
    const nav_msgs::msg::OccupancyGrid& grid,
    const std::optional<CropBounds>& bounds) {
  const int width = static_cast<int>(grid.info.width);
  const int height = static_cast<int>(grid.info.height);
  if (width <= 0 || height <= 0 ||
      grid.data.size() < static_cast<std::size_t>(width) * static_cast<std::size_t>(height)) {
    return nullptr;
  }
  const int r0 = bounds ? bounds->r0 : 0;
  const int r1 = bounds ? bounds->r1 : height;
  const int c0 = bounds ? bounds->c0 : 0;
  const int c1 = bounds ? bounds->c1 : width;
  if (r0 < 0 || c0 < 0 || r1 > height || c1 > width) {
    return nullptr;
  }
  const int crop_w = c1 - c0;
  const int crop_h = r1 - r0;
  if (crop_w <= 0 || crop_h <= 0) {
    return nullptr;
  }

  const std::size_t row_bytes = static_cast<std::size_t>(crop_w) + 1U;  // filter byte + pixels
  const std::size_t raw_size = row_bytes * static_cast<std::size_t>(crop_h);
  constexpr std::size_t kMaxBlock = 65535U;
  const std::size_t num_blocks = (raw_size + kMaxBlock - 1U) / kMaxBlock;
  const std::size_t idat_payload = 2U + raw_size + num_blocks * 5U + 4U;  // zlib hdr + blocks + adler32
  if (idat_payload > 0x7FFFFFFFU) {
    return nullptr;
  }

  // PNG: 8 sig + 25 IHDR + (12 + idat_payload) IDAT + 12 IEND
  const std::size_t total_size = 8U + 25U + 12U + idat_payload + 12U;
  auto out = std::make_shared<std::string>();
  out->resize(total_size);
  auto* const buf = reinterpret_cast<uint8_t*>(out->data());
  std::size_t pos = 0;

  // Signature
  static constexpr uint8_t kSig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
  std::memcpy(buf + pos, kSig, 8);
  pos += 8;

  // IHDR chunk (length 13, grayscale 8-bit)
  WriteBE32(buf + pos, 13U);
  pos += 4;
  uint8_t* const ihdr_start = buf + pos;
  std::memcpy(buf + pos, "IHDR", 4);
  pos += 4;
  WriteBE32(buf + pos, static_cast<uint32_t>(crop_w));
  pos += 4;
  WriteBE32(buf + pos, static_cast<uint32_t>(crop_h));
  pos += 4;
  buf[pos++] = 8;  // bit depth
  buf[pos++] = 0;  // color type 0 = grayscale
  buf[pos++] = 0;  // compression
  buf[pos++] = 0;  // filter
  buf[pos++] = 0;  // interlace
  WriteBE32(buf + pos, UpdateCrc32(0U, ihdr_start, 17U));
  pos += 4;

  // IDAT chunk header
  WriteBE32(buf + pos, static_cast<uint32_t>(idat_payload));
  pos += 4;
  uint8_t* const idat_type = buf + pos;
  std::memcpy(buf + pos, "IDAT", 4);
  pos += 4;

  // Zlib header (CM=8 deflate, CINFO=7 32K, FCHECK makes header % 31 == 0)
  buf[pos++] = 0x78;
  buf[pos++] = 0x01;

  // Stream rows directly into 65535-byte stored zlib blocks while computing Adler-32.
  constexpr uint32_t kAdlerMod = 65521U;
  uint32_t s1 = 1U;
  uint32_t s2 = 0U;
  std::size_t rem_total = raw_size;
  std::size_t block_rem = 0U;

  auto start_block = [&]() noexcept {
    const uint16_t blen = static_cast<uint16_t>(std::min(rem_total, kMaxBlock));
    const uint8_t is_final = (rem_total <= kMaxBlock) ? 1U : 0U;
    buf[pos++] = is_final;
    buf[pos++] = static_cast<uint8_t>(blen & 0xFFU);
    buf[pos++] = static_cast<uint8_t>((blen >> 8) & 0xFFU);
    const uint16_t nlen = static_cast<uint16_t>(~blen);
    buf[pos++] = static_cast<uint8_t>(nlen & 0xFFU);
    buf[pos++] = static_cast<uint8_t>((nlen >> 8) & 0xFFU);
    block_rem = blen;
  };

  auto emit_bytes = [&](const uint8_t* src, std::size_t n) noexcept {
    std::size_t off = 0;
    while (off < n) {
      if (block_rem == 0) {
        start_block();
      }
      const std::size_t chunk = std::min(n - off, block_rem);
      std::memcpy(buf + pos, src + off, chunk);
      // Fast Adler-32 in 5552-byte sub-chunks to avoid per-byte modulo.
      std::size_t j = 0;
      while (j < chunk) {
        const std::size_t sub = std::min<std::size_t>(chunk - j, 5552U);
        const uint8_t* sp = src + off + j;
        for (std::size_t k = 0; k < sub; ++k) {
          s1 += sp[k];
          s2 += s1;
        }
        s1 %= kAdlerMod;
        s2 %= kAdlerMod;
        j += sub;
      }
      pos += chunk;
      off += chunk;
      block_rem -= chunk;
      rem_total -= chunk;
    }
  };

  thread_local std::vector<uint8_t> row_buf;
  row_buf.resize(row_bytes);
  row_buf[0] = 0;  // PNG filter type 0 (None)

  for (int y = 0; y < crop_h; ++y) {
    // OccupancyGrid row 0 is bottom; image row 0 is top.
    const int r = r1 - 1 - y;
    const int8_t* src = grid.data.data() + static_cast<std::size_t>(r) * width + c0;
    uint8_t* dst = row_buf.data() + 1;
    for (int x = 0; x < crop_w; ++x) {
      dst[x] = kOccupancyGrayTable[static_cast<uint8_t>(src[x])];
    }
    emit_bytes(row_buf.data(), row_bytes);
  }

  // Zlib Adler-32 trailer
  WriteBE32(buf + pos, (s2 << 16) | s1);
  pos += 4;

  // IDAT CRC32
  WriteBE32(buf + pos, UpdateCrc32(0U, idat_type, 4U + idat_payload));
  pos += 4;

  // IEND chunk
  static constexpr uint8_t kIend[12] = {0, 0, 0, 0, 'I', 'E', 'N', 'D', 0xAE, 0x42, 0x60, 0x82};
  std::memcpy(buf + pos, kIend, 12);
  pos += 12;

  return out;
}

std::optional<MapImage> MapCache::RenderPng() {
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid;
  std::string version;
  std::optional<CropBounds> bounds;
  {
    std::lock_guard<std::mutex> state(state_lock_);
    if (!grid_) {
      return std::nullopt;
    }
    if (grid_->info.width == 0 || grid_->info.height == 0) {
      return std::nullopt;
    }
    grid = grid_;
    version = version_;
    bounds = bounds_;
    if (version == png_version_ && png_) {
      return MapImage{png_, version};
    }
  }

  std::lock_guard<std::mutex> encode(encode_lock_);
  {
    std::lock_guard<std::mutex> state(state_lock_);
    if (version == png_version_ && png_) {
      return MapImage{png_, version};
    }
  }
  std::shared_ptr<const std::string> png = EncodePng(*grid, bounds);
  encode_calls_.fetch_add(1);
  if (!png) {
    return std::nullopt;
  }
  {
    std::lock_guard<std::mutex> state(state_lock_);
    if (version == version_) {
      png_ = png;
      png_version_ = version;
    }
  }
  return MapImage{std::move(png), std::move(version)};
}

}  // namespace umeonigiri_webnav
