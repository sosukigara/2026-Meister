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
  double deskew_min_vx_mps = 0.02;
  double deskew_sign = 1.0;                // Flip to -1.0 if physical yaw sign is inverted
  int min_intensity = 15;                  // Min intensity threshold (0 disables)
  bool tilt_compensation_enabled = false;  // Project ranges via IMU roll/pitch
  double max_tilt_rad = 0.25;              // [rad] reject scans tilted beyond this
};

/// Precomputed per-scan/packet IMU tilt coefficients to avoid per-point sin/cos/hypot calls.
struct TiltTransform {
  double sin_pitch = 0.0;
  double cos_pitch_sin_roll = 0.0;
  bool valid = true;

  static TiltTransform FromRollPitch(
      double roll_rad, double pitch_rad, double max_tilt_rad = 0.25) noexcept {
    TiltTransform t{};
    if ((roll_rad * roll_rad + pitch_rad * pitch_rad) > (max_tilt_rad * max_tilt_rad)) {
      t.valid = false;
      return t;
    }
    t.sin_pitch = std::sin(pitch_rad);
    t.cos_pitch_sin_roll = std::cos(pitch_rad) * std::sin(roll_rad);
    t.valid = true;
    return t;
  }

  float Project(float range_m, double beam_angle_rad) const noexcept {
    if (!valid || !std::isfinite(range_m) || range_m <= 0.0f) {
      return std::numeric_limits<float>::infinity();
    }
    const double z_world =
        -sin_pitch * std::cos(beam_angle_rad) + cos_pitch_sin_roll * std::sin(beam_angle_rad);
    const double horiz_sq = 1.0 - z_world * z_world;
    if (horiz_sq <= 0.0) {
      return std::numeric_limits<float>::infinity();
    }
    return static_cast<float>(static_cast<double>(range_m) * std::sqrt(horiz_sq));
  }
};

struct DeskewedPoint {
  double angle_rad = 0.0;
  double range_m = 0.0;
};

/// Full SE(2) motion deskew (linear vx + angular wz) referenced to scan end time.
inline DeskewedPoint DeskewPointSE2(
    double range_m,
    double beam_angle_rad,
    double point_fraction,
    double scan_time_s,
    double vx_mps,
    double wz_rad_s,
    double min_vx_mps = 0.02,
    double min_wz_rad_s = 0.05,
    double deskew_sign = 1.0) noexcept {
  const bool has_wz = std::fabs(wz_rad_s) >= min_wz_rad_s;
  const bool has_vx = std::fabs(vx_mps) >= min_vx_mps;
  if ((!has_wz && !has_vx) || scan_time_s <= 0.0) {
    return DeskewedPoint{beam_angle_rad, range_m};
  }
  const double clamped_frac =
      point_fraction < 0.0 ? 0.0 : (point_fraction > 1.0 ? 1.0 : point_fraction);
  const double dt = (1.0 - clamped_frac) * scan_time_s;
  const double dtheta = has_wz ? (deskew_sign * wz_rad_s * dt) : 0.0;

  if (!has_vx) {
    return DeskewedPoint{beam_angle_rad - dtheta, range_m};
  }

  // Exact circular-arc displacement of robot from t_point to t_end in t_point frame.
  const double half = 0.5 * dtheta;
  const double sinc_half =
      std::fabs(half) < 1e-4 ? (1.0 - (half * half) / 6.0) : (std::sin(half) / half);
  const double chord = vx_mps * dt * sinc_half;
  const double robot_dx = chord * std::cos(half);
  const double robot_dy = chord * std::sin(half);

  // Transform point from t_point frame into t_end frame: R(-dtheta) * (p - robot_delta).
  const double px = range_m * std::cos(beam_angle_rad) - robot_dx;
  const double py = range_m * std::sin(beam_angle_rad) - robot_dy;
  const double c = std::cos(dtheta);
  const double s = std::sin(dtheta);
  const double ex = c * px + s * py;
  const double ey = -s * px + c * py;
  return DeskewedPoint{std::atan2(ey, ex), std::sqrt(ex * ex + ey * ey)};
}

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
  return TiltTransform::FromRollPitch(roll_rad, pitch_rad, max_tilt_rad)
      .Project(range_m, beam_angle_rad);
}

/// Speckle filter reusing a scratch buffer without modulo inside the hot loop.
inline size_t ApplySpeckleFilter(
    std::vector<float>& ranges,
    float max_neighbor_diff_m,
    std::vector<float>& scratch) {
  const size_t n = ranges.size();
  if (n < 3 || max_neighbor_diff_m <= 0.0f) {
    return 0;
  }

  scratch.assign(ranges.begin(), ranges.end());
  const float* const src = ranges.data();
  float* const dst = scratch.data();
  const float inf = std::numeric_limits<float>::infinity();
  size_t removed = 0;

  auto check_idx = [&](size_t i, float prev, float next) {
    const float r = src[i];
    if (!std::isfinite(r)) {
      return;
    }
    const bool near_prev = std::isfinite(prev) && std::fabs(r - prev) <= max_neighbor_diff_m;
    const bool near_next = std::isfinite(next) && std::fabs(r - next) <= max_neighbor_diff_m;
    if (!near_prev && !near_next) {
      dst[i] = inf;
      ++removed;
    }
  };

  check_idx(0, src[n - 1], src[1]);
  for (size_t i = 1; i + 1 < n; ++i) {
    check_idx(i, src[i - 1], src[i + 1]);
  }
  check_idx(n - 1, src[n - 2], src[0]);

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
