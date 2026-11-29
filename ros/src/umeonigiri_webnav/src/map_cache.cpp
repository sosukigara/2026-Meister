// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/map_cache.hpp"

#include <algorithm>
#include <array>
#include <cinttypes>
#include <cstdio>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

namespace umeonigiri_webnav {
namespace {

constexpr uint64_t kFnvOffset = 14695981039346656037ULL;
constexpr uint64_t kFnvPrime = 1099511628211ULL;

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

void HashBytes(uint64_t& h, const void* data, std::size_t len) {
  const auto* bytes = static_cast<const unsigned char*>(data);
  for (std::size_t i = 0; i < len; ++i) {
    h ^= bytes[i];
    h *= kFnvPrime;
  }
}

template <typename T>
void HashValue(uint64_t& h, const T& value) {
  HashBytes(h, &value, sizeof(T));
}

// Hash grid content (not seq) so identical republishes keep the same ETag.
std::string VersionOf(const nav_msgs::msg::OccupancyGrid& grid) {
  uint64_t h = kFnvOffset;
  HashBytes(h, grid.data.data(), grid.data.size());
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
  if (!grid) {
    std::lock_guard<std::mutex> state(state_lock_);
    grid_.reset();
    version_.clear();
    bounds_.reset();
    return;
  }
  // Compute hash and crop bounds outside state_lock_; skip crop on identical content.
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
    for (int c = 0; c < width; ++c) {
      if (row[c] < 0) {
        continue;
      }
      min_r = std::min(min_r, r);
      max_r = std::max(max_r, r);
      min_c = std::min(min_c, c);
      max_c = std::max(max_c, c);
    }
  }
  if (max_r < 0) {
    return std::nullopt;
  }
  int r0 = min_r;
  int r1 = max_r + 1;
  int c0 = min_c;
  int c1 = max_c + 1;
  // 5% margin prevents edge markers from clipping.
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

std::shared_ptr<const std::string> MapCache::EncodePng(
    const nav_msgs::msg::OccupancyGrid& grid,
    const std::optional<CropBounds>& bounds) {
  const int width = static_cast<int>(grid.info.width);
  const int height = static_cast<int>(grid.info.height);
  const int r0 = bounds ? bounds->r0 : 0;
  const int r1 = bounds ? bounds->r1 : height;
  const int c0 = bounds ? bounds->c0 : 0;
  const int c1 = bounds ? bounds->c1 : width;
  const int crop_w = c1 - c0;
  cv::Mat gray(r1 - r0, crop_w, CV_8UC1);
  for (int r = r0; r < r1; ++r) {
    const int8_t* row = grid.data.data() + static_cast<std::size_t>(r) * width + c0;
    // OccupancyGrid row 0 is bottom; image row 0 is top.
    uint8_t* out = gray.ptr<uint8_t>(r1 - 1 - r);
    for (int x = 0; x < crop_w; ++x) {
      out[x] = kOccupancyGrayTable[static_cast<uint8_t>(row[x])];
    }
  }
  std::vector<uint8_t> encoded;
  // Compression level 0: loopback-only traffic; cuts 1000x1000 encode from 62 ms to 18 ms.
  if (!cv::imencode(".png", gray, encoded, {cv::IMWRITE_PNG_COMPRESSION, 0})) {
    throw std::runtime_error("PNG の encode に失敗した");
  }
  return std::make_shared<const std::string>(
      reinterpret_cast<const char*>(encoded.data()), encoded.size());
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

  // Serialize PNG encoding; reuse if another thread finished while waiting.
  std::lock_guard<std::mutex> encode(encode_lock_);
  {
    std::lock_guard<std::mutex> state(state_lock_);
    if (version == png_version_ && png_) {
      return MapImage{png_, version};
    }
  }
  std::shared_ptr<const std::string> png = EncodePng(*grid, bounds);
  encode_calls_.fetch_add(1);
  {
    std::lock_guard<std::mutex> state(state_lock_);
    png_ = png;
    png_version_ = version;
  }
  return MapImage{std::move(png), std::move(version)};
}

}  // namespace umeonigiri_webnav
