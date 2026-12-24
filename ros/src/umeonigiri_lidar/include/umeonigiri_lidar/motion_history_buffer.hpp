// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>

namespace umeonigiri_lidar {

struct MotionSample {
  int64_t stamp_ns{0};
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
  double roll{0.0};
  double pitch{0.0};
};

/// Relative motion from knot time to scan end, expressed in the sensor frame at knot time:
/// p_end = R(-dtheta) * (p_knot - [dx, dy]).
struct DeskewKnot {
  double dtheta{0.0};
  double dx{0.0};
  double dy{0.0};
};

struct MotionDeskewTable {
  static constexpr int kSegments = 16;
  std::array<DeskewKnot, kSegments + 1> knots{};
  bool active{false};
};

inline DeskewKnot InterpolateMotion(const MotionDeskewTable& table, double fraction) noexcept {
  DeskewKnot out;
  if (!table.active) {
    return out;
  }
  const double f = std::clamp(std::isfinite(fraction) ? fraction : 1.0, 0.0, 1.0);
  const double scaled = f * static_cast<double>(MotionDeskewTable::kSegments);
  int i0 = static_cast<int>(scaled);
  if (i0 >= MotionDeskewTable::kSegments) i0 = MotionDeskewTable::kSegments - 1;
  const double t = scaled - static_cast<double>(i0);
  const DeskewKnot& a = table.knots[static_cast<std::size_t>(i0)];
  const DeskewKnot& b = table.knots[static_cast<std::size_t>(i0 + 1)];
  out.dtheta = a.dtheta + t * (b.dtheta - a.dtheta);
  out.dx = a.dx + t * (b.dx - a.dx);
  out.dy = a.dy + t * (b.dy - a.dy);
  return out;
}

inline int64_t CompensateLatencyNs(int64_t scan_end_ns, int64_t latency_ns) noexcept {
  const int64_t safe_end = std::max<int64_t>(0, scan_end_ns);
  const int64_t safe_latency = std::max<int64_t>(0, latency_ns);
  return (safe_end > safe_latency) ? (safe_end - safe_latency) : 0;
}

/// Fixed-size 64-sample ring buffer of /odom + /imu motion snapshots with zero allocation.
/// BuildDeskewTable integrates a 16-segment piecewise-linear motion profile once per scan.
class MotionHistoryBuffer {
 public:
  void Push(const MotionSample& s) noexcept {
    if (!std::isfinite(s.vx) || !std::isfinite(s.vy) || !std::isfinite(s.wz) ||
        !std::isfinite(s.roll) || !std::isfinite(s.pitch) || s.stamp_ns < 0) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    samples_[head_] = s;
    head_ = (head_ + 1) % kCapacity;
    if (count_ < kCapacity) {
      ++count_;
    }
  }

  void Clear() noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    head_ = 0;
    count_ = 0;
  }

  bool BuildDeskewTable(int64_t end_time_ns, double scan_time_s, double lidar_offset_x,
                        double lidar_offset_y, double stale_timeout_s,
                        MotionDeskewTable& out, double min_vx_mps = 0.02,
                        double min_wz_rad_s = 0.05, double deskew_sign = 1.0) const noexcept {
    out = MotionDeskewTable{};
    if (!std::isfinite(scan_time_s) || scan_time_s <= 0.0 || end_time_ns <= 0) {
      return false;
    }
    const double safe_min_vx =
        (std::isfinite(min_vx_mps) && min_vx_mps >= 0.0) ? min_vx_mps : 0.02;
    const double safe_min_wz =
        (std::isfinite(min_wz_rad_s) && min_wz_rad_s >= 0.0) ? min_wz_rad_s : 0.05;
    const double safe_sign =
        (std::isfinite(deskew_sign) && deskew_sign != 0.0) ? deskew_sign : 1.0;
    std::array<MotionSample, kCapacity> buf{};
    std::size_t n = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      n = count_;
      for (std::size_t i = 0; i < n; ++i) {
        buf[i] = samples_[(head_ + kCapacity - n + i) % kCapacity];
      }
    }
    if (n == 0) {
      return false;
    }
    std::sort(buf.begin(), buf.begin() + static_cast<std::ptrdiff_t>(n),
              [](const MotionSample& a, const MotionSample& b) {
                return a.stamp_ns < b.stamp_ns;
              });
    const double stale_ns =
        std::max(0.0, std::isfinite(stale_timeout_s) ? stale_timeout_s : 0.3) * 1e9;
    if (static_cast<double>(end_time_ns - buf[n - 1].stamp_ns) > stale_ns ||
        buf[n - 1].stamp_ns - end_time_ns > static_cast<int64_t>(stale_ns)) {
      return false;
    }
    auto sample_at = [&](double t_ns) -> MotionSample {
      if (t_ns <= static_cast<double>(buf[0].stamp_ns)) {
        return buf[0];
      }
      if (t_ns >= static_cast<double>(buf[n - 1].stamp_ns)) {
        return buf[n - 1];
      }
      std::size_t hi = 1;
      while (hi < n && static_cast<double>(buf[hi].stamp_ns) < t_ns) {
        ++hi;
      }
      const MotionSample& a = buf[hi - 1];
      const MotionSample& b = buf[hi];
      const double span = static_cast<double>(b.stamp_ns - a.stamp_ns);
      const double u = (span > 1.0) ? ((t_ns - static_cast<double>(a.stamp_ns)) / span) : 0.0;
      MotionSample out_s;
      out_s.stamp_ns = static_cast<int64_t>(t_ns);
      out_s.vx = a.vx + u * (b.vx - a.vx);
      out_s.vy = a.vy + u * (b.vy - a.vy);
      out_s.wz = a.wz + u * (b.wz - a.wz);
      out_s.roll = a.roll + u * (b.roll - a.roll);
      out_s.pitch = a.pitch + u * (b.pitch - a.pitch);
      return out_s;
    };
    constexpr int kSeg = MotionDeskewTable::kSegments;
    const double start_ns = static_cast<double>(end_time_ns) - scan_time_s * 1e9;
    const double dt_ns = scan_time_s * 1e9 / static_cast<double>(kSeg);
    std::array<double, kSeg + 1> theta{};
    std::array<double, kSeg + 1> px{};
    std::array<double, kSeg + 1> py{};
    for (int k = 0; k < kSeg; ++k) {
      const MotionSample mid = sample_at(start_ns + (static_cast<double>(k) + 0.5) * dt_ns);
      // Apply the same deadband/sign semantics as point_transform's per-point deskew.
      const double vx_eff =
          (std::isfinite(mid.vx) && std::fabs(mid.vx) >= safe_min_vx) ? mid.vx : 0.0;
      const double wz_eff =
          (std::isfinite(mid.wz) && std::fabs(mid.wz) >= safe_min_wz) ? safe_sign * mid.wz : 0.0;
      const double vy_eff = std::isfinite(mid.vy) ? mid.vy : 0.0;
      const double vx_l = vx_eff - wz_eff * lidar_offset_y;
      const double vy_l = vy_eff + wz_eff * lidar_offset_x;
      const double dt_s = dt_ns * 1e-9;
      const double theta_mid = theta[k] + 0.5 * wz_eff * dt_s;
      px[k + 1] = px[k] + dt_s * (std::cos(theta_mid) * vx_l - std::sin(theta_mid) * vy_l);
      py[k + 1] = py[k] + dt_s * (std::sin(theta_mid) * vx_l + std::cos(theta_mid) * vy_l);
      theta[k + 1] = theta[k] + wz_eff * dt_s;
    }
    const double theta_end = theta[kSeg];
    const double px_end = px[kSeg];
    const double py_end = py[kSeg];
    for (int k = 0; k <= kSeg; ++k) {
      const double dx_start = px_end - px[k];
      const double dy_start = py_end - py[k];
      const double c = std::cos(theta[k]);
      const double s = std::sin(theta[k]);
      out.knots[static_cast<std::size_t>(k)].dtheta = theta_end - theta[k];
      out.knots[static_cast<std::size_t>(k)].dx = c * dx_start + s * dy_start;
      out.knots[static_cast<std::size_t>(k)].dy = -s * dx_start + c * dy_start;
    }
    out.active = true;
    return true;
  }

 private:
  static constexpr std::size_t kCapacity = 64;
  mutable std::mutex mutex_;
  std::array<MotionSample, kCapacity> samples_{};
  std::size_t head_{0};
  std::size_t count_{0};
};

}  // namespace umeonigiri_lidar
