// SPDX-License-Identifier: MIT
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace umeonigiri_autonomy {

inline constexpr uint8_t kFreePixel = 254;
inline constexpr uint8_t kOccupiedPixel = 0;
inline constexpr uint8_t kUnknownPixel = 205;

struct MapSpec {
  double resolution{0.05};  // [m/px]
  double origin_x{-6.0};    // Bottom-left world coordinate [m]
  double origin_y{-6.0};
  double width_m{12.0};
  double height_m{12.0};

  int width() const { return static_cast<int>(width_m / resolution); }
  int height() const { return static_cast<int>(height_m / resolution); }
};

/// Row-major grid with row 0 at min y (flipped vertically when writing PGM).
std::vector<uint8_t> BuildNavWorldGrid(const MapSpec& spec = MapSpec{});

std::string FormatDouble(double value);

/// Write binary P5 PGM; returns false on I/O failure.
bool WritePgm(const std::string& path, const MapSpec& spec,
              const std::vector<uint8_t>& grid);

/// Write nav2_map_server YAML (image field is basename only); returns false on I/O failure.
bool WriteMapYaml(const std::string& path, const MapSpec& spec,
                  const std::string& image_name);

}  // namespace umeonigiri_autonomy
