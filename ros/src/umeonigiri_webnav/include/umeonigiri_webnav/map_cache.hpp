// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_MAP_CACHE_HPP_
#define UMEONIGIRI_WEBNAV_MAP_CACHE_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

#include "nav_msgs/msg/occupancy_grid.hpp"

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

// Exclusive upper bounds (r1, c1).
struct CropBounds {
  int r0;
  int r1;
  int c0;
  int c1;
};

struct MapSnapshot {
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid;
  std::string version;
  std::optional<CropBounds> bounds;
};

// Adjusts origin for cropped bounds so Web UI click coordinates stay aligned.
nlohmann::json MetadataOf(const nav_msgs::msg::OccupancyGrid& grid,
                          const std::optional<CropBounds>& bounds);

class MapCache {
 public:
  // Counters for verifying cache hits in tests without timing flakiness.
  struct Stats {
    uint64_t crop_calls = 0;
    uint64_t encode_calls = 0;
  };

  void SetGrid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid);

  // Takes state_lock_ only; never blocks on PNG encoding.
  MapSnapshot Snapshot();

  // Returns shared_ptr to cached PNG bytes to avoid per-request copies.
  std::optional<MapImage> RenderPng();

  Stats stats() const;

 private:
  static std::optional<CropBounds> CropBoundsOf(
      const nav_msgs::msg::OccupancyGrid& grid);
  static std::shared_ptr<const std::string> EncodePng(
      const nav_msgs::msg::OccupancyGrid& grid,
      const std::optional<CropBounds>& bounds);

  // Lock order: encode_lock_ -> state_lock_. Never hold state_lock_ during PNG encoding.

  std::mutex state_lock_;
  std::mutex encode_lock_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
  std::string version_;
  std::optional<CropBounds> bounds_;
  std::shared_ptr<const std::string> png_;
  std::string png_version_;
  std::atomic<uint64_t> crop_calls_{0};
  std::atomic<uint64_t> encode_calls_{0};
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_MAP_CACHE_HPP_
