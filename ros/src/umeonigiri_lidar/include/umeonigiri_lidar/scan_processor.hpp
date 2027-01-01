#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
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

/// Upper bound on queued points for a single scan; excess means the wrap was missed.
inline std::size_t PendingPointLimit(int bins) noexcept {
  const std::size_t safe_bins = static_cast<std::size_t>(std::max(bins, 0));
  return std::max<std::size_t>(safe_bins * 4U, 4096U);
}

inline bool PendingPointLimitReached(std::size_t pending_size, int bins) noexcept {
  return pending_size >= PendingPointLimit(bins);
}

inline ScanFilterConfig SanitizeScanFilterConfig(ScanFilterConfig cfg) noexcept {
  if (!std::isfinite(cfg.speckle_max_neighbor_diff_m) || cfg.speckle_max_neighbor_diff_m < 0.0f) {
    cfg.speckle_max_neighbor_diff_m = 0.25f;
  }
  if (!std::isfinite(cfg.deskew_min_wz_rad_s) || cfg.deskew_min_wz_rad_s < 0.0) {
    cfg.deskew_min_wz_rad_s = 0.05;
  }
  if (!std::isfinite(cfg.deskew_min_vx_mps) || cfg.deskew_min_vx_mps < 0.0) {
    cfg.deskew_min_vx_mps = 0.02;
  }
  if (!std::isfinite(cfg.deskew_sign) || cfg.deskew_sign == 0.0) {
    cfg.deskew_sign = 1.0;
  }
  cfg.min_intensity = std::clamp(cfg.min_intensity, 0, 255);
  if (!std::isfinite(cfg.max_tilt_rad) || cfg.max_tilt_rad < 0.0) {
    cfg.max_tilt_rad = 0.25;
  } else {
    cfg.max_tilt_rad = std::min(cfg.max_tilt_rad, 1.5);
  }
  return cfg;
}

/// Precomputed per-scan/packet IMU tilt coefficients to avoid per-point sin/cos/hypot calls.
struct TiltTransform {
  double sin_pitch = 0.0;
  double cos_pitch_sin_roll = 0.0;
  double r00 = 1.0;  // cos(pitch)
  double r01 = 0.0;  // sin(pitch) * sin(roll)
  double r11 = 1.0;  // cos(roll)
  bool valid = true;

  static TiltTransform FromRollPitch(
      double roll_rad, double pitch_rad, double max_tilt_rad = 0.25) noexcept {
    TiltTransform t{};
    if (!std::isfinite(roll_rad) || !std::isfinite(pitch_rad) ||
        !std::isfinite(max_tilt_rad) || max_tilt_rad < 0.0 ||
        std::hypot(roll_rad, pitch_rad) > max_tilt_rad) {
      t.valid = false;
      return t;
    }
    const double cr = std::cos(roll_rad);
    const double sr = std::sin(roll_rad);
    const double cp = std::cos(pitch_rad);
    const double sp = std::sin(pitch_rad);
    t.sin_pitch = sp;
    t.cos_pitch_sin_roll = cp * sr;
    t.r00 = cp;
    t.r01 = sp * sr;
    t.r11 = cr;
    t.valid = true;
    return t;
  }

  /// Zero-trig range-only projection (preserved for API compatibility).
  float ProjectCosSin(float range_m, double cos_beam, double sin_beam) const noexcept {
    if (!valid || !std::isfinite(range_m) || range_m <= 0.0f ||
        !std::isfinite(cos_beam) || !std::isfinite(sin_beam)) {
      return std::numeric_limits<float>::infinity();
    }
    const double z_world = -sin_pitch * cos_beam + cos_pitch_sin_roll * sin_beam;
    const double horiz_sq = 1.0 - z_world * z_world;
    if (horiz_sq <= 0.0) {
      return std::numeric_limits<float>::infinity();
    }
    return static_cast<float>(static_cast<double>(range_m) * std::sqrt(horiz_sq));
  }

  /// Exact 3D horizontal projection returning both corrected azimuth and range (fixes up to 15 cm @ 10 m tilt bias).
  void ProjectFullCosSin(
      double range_m, double cos_beam, double sin_beam,
      double& out_angle_rad, double& out_range_m) const noexcept {
    if (!valid || !std::isfinite(range_m) || range_m <= 0.0 ||
        !std::isfinite(cos_beam) || !std::isfinite(sin_beam)) {
      out_angle_rad = 0.0;
      out_range_m = std::numeric_limits<double>::infinity();
      return;
    }
    const double xw = r00 * cos_beam + r01 * sin_beam;
    const double yw = r11 * sin_beam;
    const double horiz_sq = xw * xw + yw * yw;
    if (horiz_sq <= 1e-12) {
      out_angle_rad = 0.0;
      out_range_m = std::numeric_limits<double>::infinity();
      return;
    }
    out_angle_rad = std::atan2(yw, xw);
    out_range_m = range_m * std::sqrt(horiz_sq);
  }

  float Project(float range_m, double beam_angle_rad) const noexcept {
    return ProjectCosSin(range_m, std::cos(beam_angle_rad), std::sin(beam_angle_rad));
  }
};

struct DeskewedPoint {
  double angle_rad = 0.0;
  double range_m = 0.0;
};

namespace detail {
// Compute sin(h), cos(h), sinc(h) with <1e-12 accuracy via degree-5/4 Taylor for |h| < 0.25 rad.
inline void FastSmallHalfAngle(double h, double& sin_h, double& cos_h, double& sinc_h) noexcept {
  if (std::fabs(h) < 0.25) {
    const double h2 = h * h;
    sinc_h = 1.0 - h2 * ((1.0 / 6.0) - h2 * (1.0 / 120.0));
    sin_h = h * sinc_h;
    cos_h = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
  } else {
    sin_h = std::sin(h);
    cos_h = std::cos(h);
    sinc_h = sin_h / h;
  }
}
}  // namespace detail

/// Fast SE(2) deskew when cos/sin of (beam_angle - dtheta) are precomputed (e.g. via recurrence).
/// Uses the exact identity: R(-dtheta)*(r*[cos a, sin a] - chord*[cos(h), sin(h)])
///                        = [r*cos(a - dtheta) - chord*cos(h), r*sin(a - dtheta) + chord*sin(h)].
inline DeskewedPoint DeskewPointSE2CosSin(
    double range_m,
    double cos_adj,
    double sin_adj,
    double dt,
    double vx_mps,
    double dtheta,
    double vy_mps = 0.0) noexcept {
  if (!std::isfinite(range_m) || range_m <= 0.0 ||
      !std::isfinite(cos_adj) || !std::isfinite(sin_adj)) {
    return DeskewedPoint{0.0, std::numeric_limits<double>::infinity()};
  }
  if (!std::isfinite(dt) || !std::isfinite(vx_mps) || !std::isfinite(dtheta) ||
      !std::isfinite(vy_mps)) {
    return DeskewedPoint{std::atan2(sin_adj, cos_adj), range_m};
  }
  const double half = 0.5 * dtheta;
  double sin_h = 0.0, cos_h = 1.0, sinc_h = 1.0;
  detail::FastSmallHalfAngle(half, sin_h, cos_h, sinc_h);
  const double chord_x = vx_mps * dt * sinc_h;
  const double chord_y = vy_mps * dt * sinc_h;
  const double ex = range_m * cos_adj - (chord_x * cos_h + chord_y * sin_h);
  const double ey = range_m * sin_adj + (chord_x * sin_h - chord_y * cos_h);
  return DeskewedPoint{std::atan2(ey, ex), std::sqrt(ex * ex + ey * ey)};
}

/// Full SE(2) motion deskew (linear vx, optional lateral vy, angular wz) referenced to scan end time.
inline DeskewedPoint DeskewPointSE2(
    double range_m,
    double beam_angle_rad,
    double point_fraction,
    double scan_time_s,
    double vx_mps,
    double wz_rad_s,
    double min_vx_mps = 0.02,
    double min_wz_rad_s = 0.05,
    double deskew_sign = 1.0,
    double vy_mps = 0.0) noexcept {
  if (!std::isfinite(range_m) || range_m <= 0.0 || !std::isfinite(beam_angle_rad) ||
      !std::isfinite(point_fraction) || !std::isfinite(scan_time_s) ||
      !std::isfinite(deskew_sign) || scan_time_s <= 0.0) {
    return DeskewedPoint{beam_angle_rad, range_m};
  }
  const double safe_min_vx =
      (std::isfinite(min_vx_mps) && min_vx_mps >= 0.0) ? min_vx_mps : 0.02;
  const double safe_min_wz =
      (std::isfinite(min_wz_rad_s) && min_wz_rad_s >= 0.0) ? min_wz_rad_s : 0.05;
  const bool has_wz = std::isfinite(wz_rad_s) && std::fabs(wz_rad_s) >= safe_min_wz;
  const bool has_vx = std::isfinite(vx_mps) && std::fabs(vx_mps) >= safe_min_vx;
  const bool has_vy = std::isfinite(vy_mps) && std::fabs(vy_mps) >= 1e-3;
  if (!has_wz && !has_vx && !has_vy) {
    return DeskewedPoint{beam_angle_rad, range_m};
  }
  const double clamped_frac =
      point_fraction < 0.0 ? 0.0 : (point_fraction > 1.0 ? 1.0 : point_fraction);
  const double dt = (1.0 - clamped_frac) * scan_time_s;
  const double dtheta = has_wz ? (deskew_sign * wz_rad_s * dt) : 0.0;

  if (!has_vx && !has_vy) {
    return DeskewedPoint{beam_angle_rad - dtheta, range_m};
  }

  const double adj = beam_angle_rad - dtheta;
  return DeskewPointSE2CosSin(
      range_m, std::cos(adj), std::sin(adj), dt, has_vx ? vx_mps : 0.0, dtheta,
      has_vy ? vy_mps : 0.0);
}

/// Angular deskew offset [deg] referenced to scan end time.
inline double ComputeDeskewAngleOffsetDeg(
    double point_fraction,
    double scan_time_s,
    double wz_rad_s,
    double min_wz_rad_s = 0.05,
    double deskew_sign = 1.0) noexcept {
  const double safe_min_wz =
      (std::isfinite(min_wz_rad_s) && min_wz_rad_s >= 0.0) ? min_wz_rad_s : 0.05;
  if (!std::isfinite(point_fraction) || !std::isfinite(scan_time_s) ||
      !std::isfinite(wz_rad_s) || !std::isfinite(deskew_sign) ||
      std::fabs(wz_rad_s) < safe_min_wz || scan_time_s <= 0.0) {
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
/// When max_neighbor_gap >= 2, scans up to that distance for the first finite neighbor on
/// each side so sparse empty bins (e.g. 500 pts mapped into 720 bins) do not erase real walls
/// while isolated spikes surrounded by finite wall points are still rejected.
inline size_t ApplySpeckleFilter(
    std::vector<float>& ranges,
    float max_neighbor_diff_m,
    std::vector<float>& scratch,
    size_t max_neighbor_gap = 1) {
  const size_t n = ranges.size();
  if (n < 3 || !std::isfinite(max_neighbor_diff_m) || max_neighbor_diff_m <= 0.0f) {
    return 0;
  }
  const size_t gap = std::max<size_t>(1, std::min(max_neighbor_gap, n / 2));

  scratch.assign(ranges.begin(), ranges.end());
  const float* const src = ranges.data();
  float* const dst = scratch.data();
  const float inf = std::numeric_limits<float>::infinity();
  size_t removed = 0;

  if (gap == 1) {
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
  } else {
    for (size_t i = 0; i < n; ++i) {
      const float r = src[i];
      if (!std::isfinite(r)) {
        continue;
      }
      // Stop at the first finite neighbor on each side so an isolated spike between
      // finite wall points is never rescued by a farther point behind the wall.
      bool near_prev = false;
      for (size_t d = 1; d <= gap; ++d) {
        const size_t idx = (i >= d) ? (i - d) : (i + n - d);
        const float v = src[idx];
        if (std::isfinite(v)) {
          near_prev = std::fabs(r - v) <= max_neighbor_diff_m;
          break;
        }
      }
      bool near_next = false;
      if (!near_prev) {
        for (size_t d = 1; d <= gap; ++d) {
          const size_t idx = (i + d < n) ? (i + d) : (i + d - n);
          const float v = src[idx];
          if (std::isfinite(v)) {
            near_next = std::fabs(r - v) <= max_neighbor_diff_m;
            break;
          }
        }
      }
      if (!near_prev && !near_next) {
        dst[i] = inf;
        ++removed;
      }
    }
  }

  ranges.swap(scratch);
  return removed;
}

inline size_t ApplySpeckleFilter(
    std::vector<float>& ranges,
    float max_neighbor_diff_m) {
  std::vector<float> scratch;
  return ApplySpeckleFilter(ranges, max_neighbor_diff_m, scratch, 1);
}

}  // namespace umeonigiri_lidar
