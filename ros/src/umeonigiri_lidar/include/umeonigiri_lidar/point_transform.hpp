// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "umeonigiri_lidar/d500_protocol.hpp"
#include "umeonigiri_lidar/motion_history_buffer.hpp"
#include "umeonigiri_lidar/scan_processor.hpp"

namespace umeonigiri_lidar {
namespace detail {

/// 0.1-degree cos/sin lookup table (3600 bins). Linear interpolation between
/// entries keeps error below ~1e-6 while avoiding trig calls in the hot loop.
struct CosSinLut {
  std::array<float, 3600> cos_tab{};
  std::array<float, 3600> sin_tab{};

  CosSinLut() {
    constexpr double kStepRad = 0.1 * M_PI / 180.0;
    for (int i = 0; i < 3600; ++i) {
      const double a = static_cast<double>(i) * kStepRad;
      cos_tab[static_cast<std::size_t>(i)] = static_cast<float>(std::cos(a));
      sin_tab[static_cast<std::size_t>(i)] = static_cast<float>(std::sin(a));
    }
  }
};

inline const CosSinLut& GetCosSinLut() {
  static const CosSinLut lut;
  return lut;
}

inline void CosSinDeg(double deg, double& c, double& s) noexcept {
  if (!std::isfinite(deg)) {
    c = 1.0;
    s = 0.0;
    return;
  }
  double a = deg;
  if (a >= 720.0 || a < 0.0) {
    a = std::fmod(a, 360.0);
    if (a < 0.0) a += 360.0;
  } else if (a >= 360.0) {
    a -= 360.0;
  }
  const double t = a * 10.0;
  const int i0 = std::clamp(static_cast<int>(t), 0, 3599);
  const double f = t - static_cast<double>(i0);
  const int i1 = (i0 + 1 == 3600) ? 0 : i0 + 1;
  const auto& lut = GetCosSinLut();
  const std::size_t u0 = static_cast<std::size_t>(i0);
  const std::size_t u1 = static_cast<std::size_t>(i1);
  c = static_cast<double>(lut.cos_tab[u0] + f * (lut.cos_tab[u1] - lut.cos_tab[u0]));
  s = static_cast<double>(lut.sin_tab[u0] + f * (lut.sin_tab[u1] - lut.sin_tab[u0]));
}

}  // namespace detail

struct PointTransformConfig {
  ScanFilterConfig filter;
  int bins{720};
  double range_min{0.12};
  double range_max{12.0};
  bool clockwise{true};
  double angle_offset_deg{0.0};
  bool mask_box_enabled{false};
  double mask_box_min_x{-0.336};
  double mask_box_max_x{0.452};
  double mask_box_min_y{-0.224};
  double mask_box_max_y{0.224};
};

struct PendingPoint {
  float x{0.0f};
  float y{0.0f};
  float fraction{0.0f};
  float range_m{0.0f};
  int16_t bin_idx{-1};
  uint8_t intensity{0};
};

/// Cartesian-integrated Tilt + SE(2) Deskew point transformer (Track L3).
/// Avoids per-point std::cos/sin/atan2/sqrt by combining tilt projection,
/// motion deskew and mask-box rejection in Cartesian space; atan2/sqrt run
/// only for points that survive filtering.
class ScanPointTransformer {
 public:
  explicit ScanPointTransformer(const PointTransformConfig& cfg) : cfg_(cfg) {}

  void ResetScan(std::vector<float>& ranges, std::vector<float>& intensities) const {
    const float inf = std::numeric_limits<float>::infinity();
    std::fill(ranges.begin(), ranges.end(), inf);
    std::fill(intensities.begin(), intensities.end(), 0.0f);
  }

  void AddPoint(double angle_deg, double point_fraction, double scan_time_s, double vx,
                double vy, double wz, bool apply_tilt, const TiltTransform& tilt,
                uint16_t distance_mm, uint8_t intensity, std::vector<float>& ranges,
                std::vector<float>& intensities) const {
    if (distance_mm == 0 || !std::isfinite(angle_deg)) {
      return;
    }
    if (cfg_.filter.min_intensity > 0 &&
        static_cast<int>(intensity) < cfg_.filter.min_intensity) {
      return;
    }
    const double flipped_deg = cfg_.clockwise ? (360.0 - angle_deg) : angle_deg;
    const double beam_deg = flipped_deg + cfg_.angle_offset_deg;
    double c = 0.0;
    double s = 0.0;
    detail::CosSinDeg(beam_deg, c, s);
    const double range_m = static_cast<double>(distance_mm) * 0.001;
    double x = range_m * c;
    double y = range_m * s;
    if (apply_tilt) {
      if (!tilt.valid) {
        return;
      }
      const double xw = tilt.r00 * c + tilt.r01 * s;
      const double yw = tilt.r11 * s;
      x = range_m * xw;
      y = range_m * yw;
      if (!std::isfinite(x) || !std::isfinite(y)) {
        return;
      }
    }
    if (cfg_.filter.deskew_enabled && std::isfinite(point_fraction) &&
        std::isfinite(scan_time_s) && scan_time_s > 0.0) {
      const int min_vx = 0.0;
      (void)min_vx;
      const bool has_vx = std::isfinite(vx) && std::fabs(vx) >= cfg_.filter.deskew_min_vx_mps;
      const bool has_vy = std::isfinite(vy) && std::fabs(vy) >= 1e-3;
      const bool has_wz = std::isfinite(wz) && std::fabs(wz) >= cfg_.filter.deskew_min_wz_rad_s;
      if (has_wz || has_vx || has_vy) {
        const double clamped_frac =
            point_fraction < 0.0 ? 0.0 : (point_fraction > 1.0 ? 1.0 : point_fraction);
        const double dt = (1.0 - clamped_frac) * scan_time_s;
        const double dtheta = has_wz ? (cfg_.filter.deskew_sign * wz * dt) : 0.0;
        const double half = 0.5 * dtheta;
        double sin_h = 0.0;
        double cos_h = 1.0;
        double sinc_h = 1.0;
        detail::FastSmallHalfAngle(half, sin_h, cos_h, sinc_h);
        const double cos_d = 2.0 * cos_h * cos_h - 1.0;
        const double sin_d = 2.0 * sin_h * cos_h;
        // R(-dtheta) * [x, y]
        double rx = x * cos_d + y * sin_d;
        double ry = -x * sin_d + y * cos_d;
        if (has_vx || has_vy) {
          const double chord_x = (has_vx ? vx : 0.0) * dt * sinc_h;
          const double chord_y = (has_vy ? vy : 0.0) * dt * sinc_h;
          rx -= chord_x * cos_h + chord_y * sin_h;
          ry -= chord_y * cos_h - chord_x * sin_h;
        }
        x = rx;
        y = ry;
      }
    }
    const double final_range = std::sqrt(x * x + y * y);
    if (!std::isfinite(final_range) || !std::isfinite(x) || !std::isfinite(y) ||
        final_range < cfg_.range_min || final_range > cfg_.range_max) {
      return;
    }
    if (cfg_.mask_box_enabled && x >= cfg_.mask_box_min_x && x <= cfg_.mask_box_max_x &&
        y >= cfg_.mask_box_min_y && y <= cfg_.mask_box_max_y) {
      return;
    }
    const double final_deg = std::atan2(y, x) * (180.0 / M_PI);
    const int index = ComputeScanBinIndex(final_deg, cfg_.bins);
    if (index < 0) {
      return;
    }
    const std::size_t u = static_cast<std::size_t>(index);
    if (!std::isfinite(ranges[u]) || final_range < static_cast<double>(ranges[u])) {
      ranges[u] = static_cast<float>(final_range);
      intensities[u] = static_cast<float>(intensity);
    }
  }

  /// Tilt-correct a raw point into Cartesian lidar coordinates and buffer it for the
  /// continuous-time motion deskew performed once at scan wrap.
  void AddPendingPoint(double angle_deg, double point_fraction, bool apply_tilt,
                       const TiltTransform& tilt, uint16_t distance_mm, uint8_t intensity,
                       std::vector<PendingPoint>& pending) const {
    if (distance_mm == 0 || !std::isfinite(angle_deg)) {
      return;
    }
    if (cfg_.filter.min_intensity > 0 &&
        static_cast<int>(intensity) < cfg_.filter.min_intensity) {
      return;
    }
    const double flipped_deg = cfg_.clockwise ? (360.0 - angle_deg) : angle_deg;
    const double beam_deg = flipped_deg + cfg_.angle_offset_deg;
    double c = 0.0;
    double s = 0.0;
    detail::CosSinDeg(beam_deg, c, s);
    const double range_m = static_cast<double>(distance_mm) * 0.001;
    double x = range_m * c;
    double y = range_m * s;
    int16_t bin_idx = -1;
    if (apply_tilt) {
      if (!tilt.valid) {
        return;
      }
      x = range_m * (tilt.r00 * c + tilt.r01 * s);
      y = range_m * (tilt.r11 * s);
      if (!std::isfinite(x) || !std::isfinite(y)) {
        return;
      }
    } else if (cfg_.bins > 0 && cfg_.bins <= 32767) {
      bin_idx = static_cast<int16_t>(ComputeScanBinIndex(beam_deg, cfg_.bins));
    }
    const double f = std::isfinite(point_fraction)
                         ? std::clamp(point_fraction, 0.0, 1.0)
                         : 1.0;
    pending.push_back({static_cast<float>(x), static_cast<float>(y),
                       static_cast<float>(f), static_cast<float>(range_m),
                       bin_idx, intensity});
  }

  /// Apply the pre-integrated per-scan motion deskew table to all buffered points.
  void ProcessPendingScan(const std::vector<PendingPoint>& pending,
                          const MotionDeskewTable& table, std::vector<float>& ranges,
                          std::vector<float>& intensities) const {
    for (const PendingPoint& p : pending) {
      double x = static_cast<double>(p.x);
      double y = static_cast<double>(p.y);
      double final_range = 0.0;
      int index = -1;
      if (!table.active && p.bin_idx >= 0) {
        // Stationary fast path: reuse precomputed polar range and bin without sqrt/atan2.
        final_range = static_cast<double>(p.range_m);
        if (!std::isfinite(final_range) || final_range < cfg_.range_min ||
            final_range > cfg_.range_max) {
          continue;
        }
        if (cfg_.mask_box_enabled && x >= cfg_.mask_box_min_x && x <= cfg_.mask_box_max_x &&
            y >= cfg_.mask_box_min_y && y <= cfg_.mask_box_max_y) {
          continue;
        }
        index = static_cast<int>(p.bin_idx);
      } else {
        if (table.active) {
          const DeskewKnot d = InterpolateMotion(table, static_cast<double>(p.fraction));
          const double c = std::cos(d.dtheta);
          const double s = std::sin(d.dtheta);
          const double ax = x - d.dx;
          const double ay = y - d.dy;
          x = c * ax + s * ay;
          y = -s * ax + c * ay;
        }
        final_range = std::sqrt(x * x + y * y);
        if (!std::isfinite(final_range) || !std::isfinite(x) || !std::isfinite(y) ||
            final_range < cfg_.range_min || final_range > cfg_.range_max) {
          continue;
        }
        if (cfg_.mask_box_enabled && x >= cfg_.mask_box_min_x && x <= cfg_.mask_box_max_x &&
            y >= cfg_.mask_box_min_y && y <= cfg_.mask_box_max_y) {
          continue;
        }
        const double final_deg = std::atan2(y, x) * (180.0 / M_PI);
        index = ComputeScanBinIndex(final_deg, cfg_.bins);
      }
      if (index < 0) {
        continue;
      }
      const std::size_t u = static_cast<std::size_t>(index);
      if (!std::isfinite(ranges[u]) || final_range < static_cast<double>(ranges[u])) {
        ranges[u] = static_cast<float>(final_range);
        intensities[u] = static_cast<float>(p.intensity);
      }
    }
  }

  std::size_t FinalizeScan(std::vector<float>& ranges, std::vector<float>& intensities,
                           std::vector<float>& scratch) const {
    if (!cfg_.filter.speckle_filter_enabled) {
      return 0;
    }
    const std::size_t removed = ApplySpeckleFilter(
        ranges, cfg_.filter.speckle_max_neighbor_diff_m, scratch, /*max_neighbor_gap=*/2);
    for (std::size_t i = 0; i < ranges.size(); ++i) {
      if (!std::isfinite(ranges[i])) {
        intensities[i] = 0.0f;
      }
    }
    return removed;
  }

 private:
  PointTransformConfig cfg_;
};

}  // namespace umeonigiri_lidar
