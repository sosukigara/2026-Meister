#pragma once

#include <cmath>
#include <limits>
#include <vector>

namespace umeonigiri_lidar {

struct ScanFilterConfig {
  bool speckle_filter_enabled = true;
  float speckle_max_neighbor_diff_m = 0.25f;
  bool deskew_enabled = true;
  double deskew_min_wz_rad_s = 0.05;
  double deskew_sign = 1.0;                // Flip to -1.0 if physical yaw sign is inverted
  int min_intensity = 15;                  // Min intensity threshold (0 disables)
  bool tilt_compensation_enabled = false;  // Project ranges via IMU roll/pitch
  double max_tilt_rad = 0.25;              // [rad] reject scans tilted beyond this
};

/// Angular deskew offset [deg] referenced to scan end time.
inline double ComputeDeskewAngleOffsetDeg(
    double point_fraction,
    double scan_time_s,
    double wz_rad_s,
    double min_wz_rad_s = 0.05,
    double deskew_sign = 1.0) noexcept {
  if (std::fabs(wz_rad_s) < min_wz_rad_s || scan_time_s <= 0.0) {
    return 0.0;
  }
  const double clamped_frac = point_fraction < 0.0 ? 0.0 : (point_fraction > 1.0 ? 1.0 : point_fraction);
  const double dt_to_end_s = (1.0 - clamped_frac) * scan_time_s;
  constexpr double kRadToDeg = 180.0 / M_PI;
  return -(deskew_sign * wz_rad_s * dt_to_end_s) * kRadToDeg;
}

/// Project 2D LiDAR range onto the horizontal plane; returns +inf if tilt exceeds max_tilt_rad.
inline float ProjectRangeToHorizontal(
    float range_m,
    double beam_angle_rad,
    double roll_rad,
    double pitch_rad,
    double max_tilt_rad = 0.25) noexcept {
  if (!std::isfinite(range_m) || range_m <= 0.0f) {
    return std::numeric_limits<float>::infinity();
  }
  if (std::hypot(roll_rad, pitch_rad) > max_tilt_rad) {
    return std::numeric_limits<float>::infinity();
  }
  // z-component of body unit vector (cos(theta), sin(theta), 0) rotated by R_y(pitch) * R_x(roll)
  const double ct = std::cos(beam_angle_rad);
  const double st = std::sin(beam_angle_rad);
  const double z_world =
      -std::sin(pitch_rad) * ct + std::cos(pitch_rad) * std::sin(roll_rad) * st;
  const double horiz_sq = 1.0 - z_world * z_world;
  if (horiz_sq <= 0.0) {
    return std::numeric_limits<float>::infinity();
  }
  return static_cast<float>(static_cast<double>(range_m) * std::sqrt(horiz_sq));
}

/// Speckle filter reusing a scratch buffer to avoid per-scan heap allocations.
inline size_t ApplySpeckleFilter(
    std::vector<float>& ranges,
    float max_neighbor_diff_m,
    std::vector<float>& scratch) {
  const size_t n = ranges.size();
  if (n < 3 || max_neighbor_diff_m <= 0.0f) {
    return 0;
  }

  scratch.assign(ranges.begin(), ranges.end());
  size_t removed = 0;

  for (size_t i = 0; i < n; ++i) {
    const float r = ranges[i];
    if (!std::isfinite(r)) {
      continue;
    }
    const float prev = ranges[(i + n - 1) % n];
    const float next = ranges[(i + 1) % n];

    const bool near_prev = std::isfinite(prev) && std::fabs(r - prev) <= max_neighbor_diff_m;
    const bool near_next = std::isfinite(next) && std::fabs(r - next) <= max_neighbor_diff_m;

    if (!near_prev && !near_next) {
      scratch[i] = std::numeric_limits<float>::infinity();
      ++removed;
    }
  }

  ranges.swap(scratch);
  return removed;
}

inline size_t ApplySpeckleFilter(
    std::vector<float>& ranges,
    float max_neighbor_diff_m) {
  std::vector<float> scratch;
  return ApplySpeckleFilter(ranges, max_neighbor_diff_m, scratch);
}

}  // namespace umeonigiri_lidar
