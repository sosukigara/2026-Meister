// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/map_generator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <utility>

namespace umeonigiri_autonomy {
namespace {

struct Grid {
  int width;
  int height;
  std::vector<uint8_t> cells;

  Grid(int w, int h) : width(w), height(h),
                       cells(static_cast<std::size_t>(w) * h, kFreePixel) {}

  uint8_t& at(int px, int py) {
    return cells[static_cast<std::size_t>(py) * width + px];
  }
};

std::pair<int, int> WorldToPixel(const MapSpec& spec, double wx, double wy) {
  // Truncate toward zero to match original Python map generator.
  return {static_cast<int>((wx - spec.origin_x) / spec.resolution),
          static_cast<int>((wy - spec.origin_y) / spec.resolution)};
}

double CellCenterX(const MapSpec& spec, int px) {
  return spec.origin_x + (px + 0.5) * spec.resolution;
}

double CellCenterY(const MapSpec& spec, int py) {
  return spec.origin_y + (py + 0.5) * spec.resolution;
}

void DrawBox(Grid& grid, const MapSpec& spec, double cx, double cy, double sx,
             double sy, double yaw) {
  const double half_x = sx / 2.0;
  const double half_y = sy / 2.0;
  const double cos_a = std::cos(yaw);
  const double sin_a = std::sin(yaw);

  double min_x = 1e9;
  double max_x = -1e9;
  double min_y = 1e9;
  double max_y = -1e9;
  for (const double dx : {-half_x, half_x}) {
    for (const double dy : {-half_y, half_y}) {
      const double rx = cx + dx * cos_a - dy * sin_a;
      const double ry = cy + dx * sin_a + dy * cos_a;
      min_x = std::min(min_x, rx);
      max_x = std::max(max_x, rx);
      min_y = std::min(min_y, ry);
      max_y = std::max(max_y, ry);
    }
  }

  const auto [px_min, py_min] = WorldToPixel(spec, min_x, min_y);
  const auto [px_max, py_max] = WorldToPixel(spec, max_x, max_y);

  for (int py = std::max(0, py_min); py < std::min(grid.height, py_max + 1); ++py) {
    for (int px = std::max(0, px_min); px < std::min(grid.width, px_max + 1); ++px) {
      const double wx = CellCenterX(spec, px);
      const double wy = CellCenterY(spec, py);
      const double lx = (wx - cx) * cos_a + (wy - cy) * sin_a;
      const double ly = -(wx - cx) * sin_a + (wy - cy) * cos_a;
      if (std::abs(lx) <= half_x && std::abs(ly) <= half_y) {
        grid.at(px, py) = kOccupiedPixel;
      }
    }
  }
}

void DrawCylinder(Grid& grid, const MapSpec& spec, double cx, double cy, double radius) {
  const auto [px_c, py_c] = WorldToPixel(spec, cx, cy);
  const int r_px = static_cast<int>(radius / spec.resolution) + 1;
  for (int py = std::max(0, py_c - r_px); py < std::min(grid.height, py_c + r_px + 1); ++py) {
    for (int px = std::max(0, px_c - r_px); px < std::min(grid.width, px_c + r_px + 1); ++px) {
      const double wx = CellCenterX(spec, px);
      const double wy = CellCenterY(spec, py);
      if ((wx - cx) * (wx - cx) + (wy - cy) * (wy - cy) <= radius * radius) {
        grid.at(px, py) = kOccupiedPixel;
      }
    }
  }
}

bool ValidateMapDimensions(const MapSpec& spec, int& width_out, int& height_out) {
  if (!std::isfinite(spec.resolution) || spec.resolution <= 0.0 ||
      !std::isfinite(spec.width_m) || spec.width_m <= 0.0 ||
      !std::isfinite(spec.height_m) || spec.height_m <= 0.0 ||
      !std::isfinite(spec.origin_x) || !std::isfinite(spec.origin_y)) {
    return false;
  }
  constexpr double kMaxDimPx = 65536.0;
  const double raw_w = spec.width_m / spec.resolution;
  const double raw_h = spec.height_m / spec.resolution;
  if (!std::isfinite(raw_w) || !std::isfinite(raw_h) ||
      raw_w < 1.0 || raw_h < 1.0 || raw_w > kMaxDimPx || raw_h > kMaxDimPx) {
    return false;
  }
  width_out = static_cast<int>(raw_w);
  height_out = static_cast<int>(raw_h);
  return width_out > 0 && height_out > 0;
}

}  // namespace

std::vector<uint8_t> BuildNavWorldGrid(const MapSpec& spec) {
  int w = 0;
  int h = 0;
  if (!ValidateMapDimensions(spec, w, h)) {
    return {};
  }
  Grid grid(w, h);

  DrawBox(grid, spec, 0.0, 5.0, 10.2, 0.2, 0.0);
  DrawBox(grid, spec, 0.0, -5.0, 10.2, 0.2, 0.0);
  DrawBox(grid, spec, 5.0, 0.0, 0.2, 10.2, 0.0);
  DrawBox(grid, spec, -5.0, 0.0, 0.2, 10.2, 0.0);

  DrawBox(grid, spec, -1.5, -3.0, 0.15, 4.0, 0.0);
  DrawBox(grid, spec, 1.5, 2.75, 0.15, 4.5, 0.0);
  DrawBox(grid, spec, -3.75, 1.5, 2.5, 0.15, 0.0);
  DrawBox(grid, spec, 3.5, -1.5, 3.0, 0.15, 0.0);

  DrawCylinder(grid, spec, -3.0, -3.0, 0.25);
  DrawCylinder(grid, spec, 3.0, 3.0, 0.25);

  DrawBox(grid, spec, -3.0, 3.2, 0.5, 0.5, 0.3);
  DrawBox(grid, spec, 3.7, -3.7, 0.6, 0.4, -0.5);

  // Leave outside the enclosure as unknown.
  for (int py = 0; py < grid.height; ++py) {
    for (int px = 0; px < grid.width; ++px) {
      const double wx = CellCenterX(spec, px);
      const double wy = CellCenterY(spec, py);
      if ((std::abs(wx) > 5.05 || std::abs(wy) > 5.05) &&
          grid.at(px, py) != kOccupiedPixel) {
        grid.at(px, py) = kUnknownPixel;
      }
    }
  }

  return std::move(grid.cells);
}

bool WritePgm(const std::string& path, const MapSpec& spec,
              const std::vector<uint8_t>& grid) {
  int w = 0;
  int h = 0;
  if (!ValidateMapDimensions(spec, w, h) ||
      grid.size() < static_cast<std::size_t>(w) * static_cast<std::size_t>(h)) {
    return false;
  }
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    return false;
  }
  out << "P5\n" << w << ' ' << h << "\n255\n";
  // PGM row 0 is top of image (max y); grid is ascending y.
  for (int row = h - 1; row >= 0; --row) {
    const auto offset = static_cast<std::size_t>(row) * static_cast<std::size_t>(w);
    out.write(reinterpret_cast<const char*>(grid.data() + offset), w);
  }
  // Check stream state after flush to catch disk-full errors.
  out.flush();
  return static_cast<bool>(out);
}

std::string FormatDouble(double value) {
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.15g", value);
  std::string text(buffer);
  if (text.find('.') == std::string::npos && text.find('e') == std::string::npos &&
      text.find("inf") == std::string::npos && text.find("nan") == std::string::npos) {
    text += ".0";
  }
  return text;
}

bool WriteMapYaml(const std::string& path, const MapSpec& spec,
                  const std::string& image_name) {
  if (image_name.empty() ||
      !std::isfinite(spec.resolution) || spec.resolution <= 0.0 ||
      !std::isfinite(spec.origin_x) || !std::isfinite(spec.origin_y)) {
    return false;
  }
  std::ofstream out(path);
  if (!out) {
    return false;
  }
  out << "image: " << image_name << "\n";
  out << "mode: trinary\n";
  out << "resolution: " << FormatDouble(spec.resolution) << "\n";
  out << "origin: [" << FormatDouble(spec.origin_x) << ", "
      << FormatDouble(spec.origin_y) << ", 0.0]\n";
  out << "negate: 0\n";
  out << "occupied_thresh: 0.65\n";
  out << "free_thresh: 0.25\n";
  out.flush();
  return static_cast<bool>(out);
}

}  // namespace umeonigiri_autonomy
