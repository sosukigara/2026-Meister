#pragma once

#include <array>
#include <cmath>
#include <cstdint>

namespace umeonigiri_serial_bridge {

struct SteerWlsResult {
  bool valid{false};
  bool multi_slip{false};
  int excluded{0};
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

namespace wls_detail {

inline bool Solve3x3(const double m[3][3], const double b[3], double x[3]) noexcept {
  const double det =
      m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
      m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
      m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  if (!std::isfinite(det) || std::fabs(det) < 1e-12) {
    return false;
  }
  const double inv = 1.0 / det;
  x[0] = (b[0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
          m[0][1] * (b[1] * m[2][2] - m[1][2] * b[2]) +
          m[0][2] * (b[1] * m[2][1] - m[1][1] * b[2])) * inv;
  x[1] = (m[0][0] * (b[1] * m[2][2] - m[1][2] * b[2]) -
          b[0] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
          m[0][2] * (m[1][0] * b[2] - b[1] * m[2][0])) * inv;
  x[2] = (m[0][0] * (m[1][1] * b[2] - b[1] * m[2][1]) -
          m[0][1] * (m[1][0] * b[2] - b[1] * m[2][0]) +
          b[0] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])) * inv;
  return std::isfinite(x[0]) && std::isfinite(x[1]) && std::isfinite(x[2]);
}

}  // namespace wls_detail

/// Weighted least-squares 6-wheel body velocity estimate from actual steering angles.
/// steer_rad order: [FL, FR, RL, RR] mapped to wheel indices [0, 1, 4, 5]; middle wheels
/// are fixed (delta = 0). Wheels with residuals above slip_residual_mps get zero weight.
inline SteerWlsResult SolveSixWheelSteerWls(
    const std::array<double, 6>& wheel_speed_mps,
    const std::array<double, 4>& steer_rad,
    const std::array<double, 6>& wheel_x_m,
    const std::array<double, 6>& wheel_y_m,
    double slip_residual_mps,
    int max_excluded) noexcept {
  SteerWlsResult out;
  for (double v : wheel_speed_mps) {
    if (!std::isfinite(v)) return out;
  }
  for (double s : steer_rad) {
    if (!std::isfinite(s)) return out;
  }
  static constexpr int kWheelToSteer[6] = {0, 1, -1, -1, 2, 3};
  std::array<uint8_t, 6> weight{};
  weight.fill(1);
  auto solve_with_weights = [&]() -> bool {
    double m[3][3] = {};
    double b[3] = {};
    for (int i = 0; i < 6; ++i) {
      if (!weight[static_cast<std::size_t>(i)]) continue;
      const double x = wheel_x_m[static_cast<std::size_t>(i)];
      const double y = wheel_y_m[static_cast<std::size_t>(i)];
      const double delta =
          (kWheelToSteer[i] >= 0) ? steer_rad[static_cast<std::size_t>(kWheelToSteer[i])] : 0.0;
      const double v = wheel_speed_mps[static_cast<std::size_t>(i)];
      const double zx = v * std::cos(delta);
      const double zy = v * std::sin(delta);
      m[0][0] += 1.0;
      m[0][1] += 0.0;
      m[0][2] += -y;
      m[1][1] += 1.0;
      m[1][2] += x;
      m[2][2] += x * x + y * y;
      b[0] += zx;
      b[1] += zy;
      b[2] += -y * zx + x * zy;
    }
    m[1][0] = m[0][1];
    m[2][0] = m[0][2];
    m[2][1] = m[1][2];
    double sol[3] = {};
    if (!wls_detail::Solve3x3(m, b, sol)) return false;
    out.vx = sol[0];
    out.vy = sol[1];
    out.wz = sol[2];
    return true;
  };
  if (!solve_with_weights()) return out;

  const double max_res = std::max(0.0, slip_residual_mps);
  std::array<int, 6> outliers{};
  int outlier_count = 0;
  for (int i = 0; i < 6; ++i) {
    const double x = wheel_x_m[static_cast<std::size_t>(i)];
    const double y = wheel_y_m[static_cast<std::size_t>(i)];
    const double delta =
        (kWheelToSteer[i] >= 0) ? steer_rad[static_cast<std::size_t>(kWheelToSteer[i])] : 0.0;
    const double v = wheel_speed_mps[static_cast<std::size_t>(i)];
    const double zx = v * std::cos(delta);
    const double zy = v * std::sin(delta);
    const double px = out.vx - out.wz * y;
    const double py = out.vy + out.wz * x;
    const double residual = std::hypot(px - zx, py - zy);
    if (residual > max_res) {
      outliers[static_cast<std::size_t>(outlier_count++)] = i;
    }
  }
  const int allowed = std::max(0, std::min(max_excluded, 2));
  if (outlier_count > 0) {
    if (outlier_count > allowed) {
      out.multi_slip = true;
      return out;
    }
    for (int k = 0; k < outlier_count; ++k) {
      weight[static_cast<std::size_t>(outliers[static_cast<std::size_t>(k)])] = 0;
    }
    if (!solve_with_weights()) return out;
    out.excluded = outlier_count;
  }
  out.valid = std::isfinite(out.vx) && std::isfinite(out.vy) && std::isfinite(out.wz);
  return out;
}

/// Rotate body-frame translational covariance diag(var_long, var_lat) into odom frame.
inline void ComputeRotatedPoseCovariance(double yaw_rad, double var_long, double var_lat,
                                         double& cov_xx, double& cov_xy, double& cov_yy) noexcept {
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  const double c2 = c * c;
  const double s2 = s * s;
  cov_xx = c2 * var_long + s2 * var_lat;
  cov_yy = s2 * var_long + c2 * var_lat;
  cov_xy = c * s * (var_long - var_lat);
}

}  // namespace umeonigiri_serial_bridge
