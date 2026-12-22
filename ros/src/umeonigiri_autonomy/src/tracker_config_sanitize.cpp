// SPDX-License-Identifier: MIT
#include "exact_path_tracker_internal.hpp"

#include <algorithm>
#include <cmath>

namespace umeonigiri_autonomy {

TrackerConfig SanitizeTrackerConfig(TrackerConfig cfg) {
  auto finite_or = [](double v, double fallback) {
    return std::isfinite(v) ? v : fallback;
  };
  cfg.wheelbase_m = (std::isfinite(cfg.wheelbase_m) && cfg.wheelbase_m > 1e-4)
                        ? cfg.wheelbase_m
                        : 0.6075;
  cfg.max_linear_vel = std::max(0.0, finite_or(cfg.max_linear_vel, 0.50));
  cfg.min_linear_vel = std::clamp(finite_or(cfg.min_linear_vel, 0.08), 0.0, cfg.max_linear_vel);
  cfg.max_angular_vel = std::max(1e-3, finite_or(cfg.max_angular_vel, 1.40));
  cfg.max_linear_accel = std::max(1e-3, finite_or(cfg.max_linear_accel, 0.90));
  cfg.max_linear_decel = std::max(1e-3, finite_or(cfg.max_linear_decel, 1.10));
  cfg.max_angular_accel = std::max(1e-3, finite_or(cfg.max_angular_accel, 2.40));
  cfg.max_lateral_accel = std::max(1e-3, finite_or(cfg.max_lateral_accel, 0.45));
  cfg.k_y = std::max(0.1, finite_or(cfg.k_y, 12.0));
  cfg.k_theta = std::max(0.1, finite_or(cfg.k_theta, 4.2));
  cfg.k_i_lat = std::max(0.0, finite_or(cfg.k_i_lat, 0.55));
  cfg.max_lat_integral_rad = std::max(0.0, finite_or(cfg.max_lat_integral_rad, 0.18));
  cfg.damping_ratio = std::max(0.5, finite_or(cfg.damping_ratio, 1.00));
  cfg.actuator_lag_s = std::clamp(finite_or(cfg.actuator_lag_s, 0.08), 0.0, 0.25);
  cfg.curvature_lookahead_m = std::max(0.0, finite_or(cfg.curvature_lookahead_m, 0.0));
  cfg.min_turning_radius_m = std::max(0.0, finite_or(cfg.min_turning_radius_m, 0.0));
  cfg.max_steer_rate_rad_s = std::max(0.05, finite_or(cfg.max_steer_rate_rad_s, 2.2));
  cfg.steer_align_tolerance_rad =
      std::max(0.005, finite_or(cfg.steer_align_tolerance_rad, 0.10));
  cfg.steer_align_timeout_s =
      std::max(0.0, finite_or(cfg.steer_align_timeout_s, 0.6));
  cfg.steer_time_constant_s =
      std::clamp(finite_or(cfg.steer_time_constant_s, 0.04), 0.005, 0.5);
  cfg.terminal_max_reverse_m =
      std::max(0.0, finite_or(cfg.terminal_max_reverse_m, 0.15));
  cfg.start_rotate_enter_rad = std::max(0.05, finite_or(cfg.start_rotate_enter_rad, 1.15));
  cfg.start_rotate_exit_rad = std::clamp(finite_or(cfg.start_rotate_exit_rad, 0.10), 0.01,
                                         cfg.start_rotate_enter_rad);
  const double min_rotate_vel = std::min(0.05, cfg.max_angular_vel);
  cfg.start_rotate_vel =
      std::clamp(finite_or(cfg.start_rotate_vel, 1.00), min_rotate_vel, cfg.max_angular_vel);
  cfg.goal_xy_tolerance = std::max(0.005, finite_or(cfg.goal_xy_tolerance, 0.12));
  cfg.goal_yaw_tolerance = std::max(0.0, finite_or(cfg.goal_yaw_tolerance, 3.15));
  return cfg;
}

}  // namespace umeonigiri_autonomy
