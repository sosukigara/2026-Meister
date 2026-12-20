#ifndef UMEONIGIRI_MOVEIT_CONFIG__MAP_SAFETY_HPP_
#define UMEONIGIRI_MOVEIT_CONFIG__MAP_SAFETY_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include "umeonigiri_moveit_config/grasp_core.hpp"

namespace umeonigiri_grasp
{

struct OccupancyGrid2D
{
  int width = 0;
  int height = 0;
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  double origin_yaw = 0.0;
  std::vector<int8_t> data;

  bool valid() const noexcept
  {
    return width > 0 && height > 0 &&
           std::isfinite(resolution) && resolution > 1e-6 &&
           std::isfinite(origin_x) && std::isfinite(origin_y) && std::isfinite(origin_yaw) &&
           data.size() >= static_cast<size_t>(width) * static_cast<size_t>(height);
  }
};

struct MapSafetyConfig
{
  // Half-dimensions of the physical robot chassis in base_footprint frame [m].
  double footprint_half_x_m = 0.394;
  double footprint_half_y_m = 0.224;
  // Extra clearance buffer around the physical footprint [m].
  double safety_margin_m = 0.06;
  // OccupancyGrid cells with value >= occupied_threshold are treated as walls/obstacles.
  int8_t occupied_threshold = 50;
  // Whether unknown (-1) cells and out-of-map space block base motion.
  bool block_unknown = false;
  // Discretization steps for swept collision checking.
  double check_step_m = 0.03;
  double check_step_rad = 0.05;
  // Real-time lookahead horizon used inside cmd_vel execution loops.
  double stop_lookahead_m = 0.08;
  double stop_lookahead_rad = 0.08;
};

struct SafeMotionClamp
{
  double value = 0.0;
  bool clamped = false;
};

struct SafeBaseManeuver
{
  double turn_rad = 0.0;
  double drive_m = 0.0;
  bool turn_clamped = false;
  bool drive_clamped = false;
  bool blocked = false;
};

// Composes two 2D rigid transforms (e.g., map->odom composed with odom->base_footprint).
inline BasePose2D compose_pose_2d(const BasePose2D & a, const BasePose2D & b) noexcept
{
  const double c = std::cos(a.yaw);
  const double s = std::sin(a.yaw);
  return BasePose2D{
    a.x + c * b.x - s * b.y,
    a.y + s * b.x + c * b.y,
    wrap_angle_pi(a.yaw + b.yaw),
  };
}

// Returns the signed Euclidean clearance [m] between the robot's physical rectangular
// footprint at `pose` (in map frame) and the nearest occupied cell within
// `search_pad_m` outside the footprint.
//   > 0 : collision-free physical footprint (value is distance to nearest wall cell)
//   <= 0: physical footprint overlaps a wall cell (or unknown space if block_unknown=true)
inline double footprint_wall_clearance_m(
  const OccupancyGrid2D & grid,
  const BasePose2D & pose,
  const MapSafetyConfig & cfg,
  double search_pad_m = 0.25) noexcept
{
  if (!grid.valid()) {
    return -std::numeric_limits<double>::infinity();
  }
  if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw)) {
    return -1.0;
  }

  const double hx0 = std::max(0.01,
      std::isfinite(cfg.footprint_half_x_m) ? cfg.footprint_half_x_m : 0.394);
  const double hy0 = std::max(0.01,
      std::isfinite(cfg.footprint_half_y_m) ? cfg.footprint_half_y_m : 0.224);
  const double safe_pad = std::isfinite(search_pad_m) ? search_pad_m : 0.25;
  const double pad = std::max(safe_pad, cfg.safety_margin_m + grid.resolution);
  const double hx_search = hx0 + pad;
  const double hy_search = hy0 + pad;

  const double c_pose = std::cos(pose.yaw);
  const double s_pose = std::sin(pose.yaw);
  const double c_orig = std::cos(grid.origin_yaw);
  const double s_orig = std::sin(grid.origin_yaw);
  const double inv_res = 1.0 / grid.resolution;

  // Project the 4 inflated search-box corners into map grid indices to form a tight AABB.
  constexpr std::array<std::array<double, 2>, 4> kSigns = {{
    {1.0, 1.0}, {1.0, -1.0}, {-1.0, 1.0}, {-1.0, -1.0}
  }};

  double gx_min_f = std::numeric_limits<double>::infinity();
  double gx_max_f = -std::numeric_limits<double>::infinity();
  double gy_min_f = std::numeric_limits<double>::infinity();
  double gy_max_f = -std::numeric_limits<double>::infinity();

  bool out_of_bounds_physical = false;
  for (const auto & sg : kSigns) {
    // Check physical footprint corners against map bounds if unknown space is blocked.
    if (cfg.block_unknown) {
      const double lx_p = sg[0] * (hx0 + cfg.safety_margin_m);
      const double ly_p = sg[1] * (hy0 + cfg.safety_margin_m);
      const double wx_p = pose.x + c_pose * lx_p - s_pose * ly_p;
      const double wy_p = pose.y + s_pose * lx_p + c_pose * ly_p;
      const double dx_p = wx_p - grid.origin_x;
      const double dy_p = wy_p - grid.origin_y;
      const double mx_p = (c_orig * dx_p + s_orig * dy_p) * inv_res;
      const double my_p = (-s_orig * dx_p + c_orig * dy_p) * inv_res;
      if (mx_p < 0.0 || mx_p >= static_cast<double>(grid.width) ||
        my_p < 0.0 || my_p >= static_cast<double>(grid.height))
      {
        out_of_bounds_physical = true;
      }
    }

    const double lx = sg[0] * hx_search;
    const double ly = sg[1] * hy_search;
    const double wx = pose.x + c_pose * lx - s_pose * ly;
    const double wy = pose.y + s_pose * lx + c_pose * ly;
    const double dx = wx - grid.origin_x;
    const double dy = wy - grid.origin_y;
    const double mx = (c_orig * dx + s_orig * dy) * inv_res;
    const double my = (-s_orig * dx + c_orig * dy) * inv_res;
    gx_min_f = std::min(gx_min_f, mx);
    gx_max_f = std::max(gx_max_f, mx);
    gy_min_f = std::min(gy_min_f, my);
    gy_max_f = std::max(gy_max_f, my);
  }

  if (out_of_bounds_physical) {
    return -1.0;
  }

  const int gx_min = std::max(0, static_cast<int>(std::floor(gx_min_f)));
  const int gx_max = std::min(grid.width - 1, static_cast<int>(std::ceil(gx_max_f)));
  const int gy_min = std::max(0, static_cast<int>(std::floor(gy_min_f)));
  const int gy_max = std::min(grid.height - 1, static_cast<int>(std::ceil(gy_max_f)));
  if (gx_min > gx_max || gy_min > gy_max) {
    return cfg.block_unknown ? -1.0 : std::numeric_limits<double>::infinity();
  }

  const double half_cell = 0.5 * grid.resolution;
  const double hx_eff = hx0 + half_cell;
  const double hy_eff = hy0 + half_cell;
  double min_clearance = std::numeric_limits<double>::infinity();

  for (int gy = gy_min; gy <= gy_max; ++gy) {
    const size_t row_off = static_cast<size_t>(gy) * static_cast<size_t>(grid.width);
    const double my_m = (static_cast<double>(gy) + 0.5) * grid.resolution;
    for (int gx = gx_min; gx <= gx_max; ++gx) {
      const int8_t v = grid.data[row_off + static_cast<size_t>(gx)];
      const bool is_obs = (v >= cfg.occupied_threshold) || (cfg.block_unknown && v < 0);
      if (!is_obs) {
        continue;
      }

      const double mx_m = (static_cast<double>(gx) + 0.5) * grid.resolution;
      const double wx = grid.origin_x + c_orig * mx_m - s_orig * my_m;
      const double wy = grid.origin_y + s_orig * mx_m + c_orig * my_m;

      const double dx = wx - pose.x;
      const double dy = wy - pose.y;
      const double lx = c_pose * dx + s_pose * dy;
      const double ly = -s_pose * dx + c_pose * dy;

      const double ox = std::abs(lx) - hx_eff;
      const double oy = std::abs(ly) - hy_eff;
      double dist = 0.0;
      if (ox <= 0.0 && oy <= 0.0) {
        dist = std::max(ox, oy);
      } else {
        const double px = std::max(0.0, ox);
        const double py = std::max(0.0, oy);
        dist = std::hypot(px, py);
      }
      if (dist < min_clearance) {
        min_clearance = dist;
      }
    }
  }
  return min_clearance;
}

// Allows moving to `cand_clearance` if it satisfies the safety margin, OR if the robot
// started inside the safety margin and the step strictly increases clearance away from the wall
// while staying clear of the physical footprint.
inline bool is_clearance_step_allowed(
  double prev_clearance,
  double cand_clearance,
  const MapSafetyConfig & cfg) noexcept
{
  if (cand_clearance >= cfg.safety_margin_m) {
    return true;
  }
  if (prev_clearance < cfg.safety_margin_m &&
    (prev_clearance <= 0.0 || cand_clearance > 0.0) &&
    cand_clearance > prev_clearance + 1e-4)
  {
    return true;
  }
  return false;
}

// Sweeps an in-place rotation from `start_pose` toward `requested_turn_rad` and clamps it
// before any corner of the rectangular chassis enters a wall or safety margin.
inline SafeMotionClamp compute_safe_rotation(
  const OccupancyGrid2D & grid,
  const BasePose2D & start_pose,
  double requested_turn_rad,
  const MapSafetyConfig & cfg) noexcept
{
  if (!std::isfinite(requested_turn_rad) ||
    !std::isfinite(start_pose.x) || !std::isfinite(start_pose.y) || !std::isfinite(start_pose.yaw))
  {
    return SafeMotionClamp{0.0, true};
  }
  const double abs_turn = std::abs(requested_turn_rad);
  if (abs_turn <= 1e-6) {
    return SafeMotionClamp{requested_turn_rad, false};
  }
  if (!grid.valid()) {
    return SafeMotionClamp{0.0, true};
  }

  const double search_pad = cfg.safety_margin_m + 0.15;
  double prev_c = footprint_wall_clearance_m(grid, start_pose, cfg, search_pad);
  const double step = std::max(0.01, std::isfinite(cfg.check_step_rad) ? cfg.check_step_rad : 0.05);
  const int n_steps = std::clamp(static_cast<int>(std::ceil(abs_turn / step)), 1, 10000);
  const double sign = (requested_turn_rad >= 0.0) ? 1.0 : -1.0;

  double safe_turn = 0.0;
  for (int i = 1; i <= n_steps; ++i) {
    const double frac = static_cast<double>(i) / static_cast<double>(n_steps);
    const double cand_turn = sign * abs_turn * frac;
    const BasePose2D cand{start_pose.x, start_pose.y, wrap_angle_pi(start_pose.yaw + cand_turn)};
    const double cand_c = footprint_wall_clearance_m(grid, cand, cfg, search_pad);
    if (!is_clearance_step_allowed(prev_c, cand_c, cfg)) {
      return SafeMotionClamp{safe_turn, true};
    }
    safe_turn = cand_turn;
    prev_c = cand_c;
  }
  return SafeMotionClamp{requested_turn_rad, false};
}

// Sweeps a straight forward (+m) or reverse (-m) shift from `start_pose` and clamps it
// before the chassis enters a wall or safety margin.
inline SafeMotionClamp compute_safe_shift(
  const OccupancyGrid2D & grid,
  const BasePose2D & start_pose,
  double requested_drive_m,
  const MapSafetyConfig & cfg) noexcept
{
  if (!std::isfinite(requested_drive_m) ||
    !std::isfinite(start_pose.x) || !std::isfinite(start_pose.y) || !std::isfinite(start_pose.yaw))
  {
    return SafeMotionClamp{0.0, true};
  }
  const double abs_dist = std::abs(requested_drive_m);
  if (abs_dist <= 1e-6) {
    return SafeMotionClamp{requested_drive_m, false};
  }
  if (!grid.valid()) {
    return SafeMotionClamp{0.0, true};
  }

  const double search_pad = cfg.safety_margin_m + 0.15;
  double prev_c = footprint_wall_clearance_m(grid, start_pose, cfg, search_pad);
  const double step = std::max(0.01, std::isfinite(cfg.check_step_m) ? cfg.check_step_m : 0.03);
  const int n_steps = std::clamp(static_cast<int>(std::ceil(abs_dist / step)), 1, 10000);
  const double dir = (requested_drive_m >= 0.0) ? 1.0 : -1.0;
  const double c_yaw = std::cos(start_pose.yaw);
  const double s_yaw = std::sin(start_pose.yaw);

  double safe_drive = 0.0;
  for (int i = 1; i <= n_steps; ++i) {
    const double frac = static_cast<double>(i) / static_cast<double>(n_steps);
    const double d = dir * abs_dist * frac;
    const BasePose2D cand{start_pose.x + c_yaw * d, start_pose.y + s_yaw * d, start_pose.yaw};
    const double cand_c = footprint_wall_clearance_m(grid, cand, cfg, search_pad);
    if (!is_clearance_step_allowed(prev_c, cand_c, cfg)) {
      return SafeMotionClamp{safe_drive, true};
    }
    safe_drive = d;
    prev_c = cand_c;
  }
  return SafeMotionClamp{requested_drive_m, false};
}

// Clamps a planned turn-then-drive base alignment maneuver against the current occupancy map.
inline SafeBaseManeuver plan_safe_base_alignment(
  const OccupancyGrid2D & grid,
  const BasePose2D & current_pose,
  const BaseAlignmentManeuver & maneuver,
  const MapSafetyConfig & cfg) noexcept
{
  SafeBaseManeuver out{};
  const auto safe_turn = compute_safe_rotation(grid, current_pose, maneuver.turn_rad, cfg);
  out.turn_rad = safe_turn.value;
  out.turn_clamped = safe_turn.clamped;

  const BasePose2D after_turn{
    current_pose.x,
    current_pose.y,
    wrap_angle_pi(current_pose.yaw + out.turn_rad),
  };
  const auto safe_drive = compute_safe_shift(grid, after_turn, maneuver.drive_m, cfg);
  out.drive_m = safe_drive.value;
  out.drive_clamped = safe_drive.clamped;

  const bool turn_executable = std::abs(out.turn_rad) > 0.025;
  const bool drive_executable = std::abs(out.drive_m) > 0.015;
  out.blocked = maneuver.needed && !turn_executable && !drive_executable;
  return out;
}

// Real-time lookahead guard called at every control tick while publishing cmd_vel.
// Returns false if continuing at (vx, wz) for the configured lookahead horizon would
// collide with a wall or violate the safety margin (unless strictly escaping a wall).
inline bool is_live_motion_safe(
  const OccupancyGrid2D & grid,
  const BasePose2D & current_pose,
  double vx_mps,
  double wz_radps,
  const MapSafetyConfig & cfg) noexcept
{
  if (!std::isfinite(vx_mps) || !std::isfinite(wz_radps) ||
    !std::isfinite(current_pose.x) || !std::isfinite(current_pose.y) ||
    !std::isfinite(current_pose.yaw))
  {
    return false;
  }
  if (!grid.valid()) {
    return false;
  }
  if (std::abs(vx_mps) > 1e-4) {
    const double look_d = std::copysign(std::max(0.02, cfg.stop_lookahead_m), vx_mps);
    const auto res = compute_safe_shift(grid, current_pose, look_d, cfg);
    if (res.clamped) {
      return false;
    }
  }
  if (std::abs(wz_radps) > 1e-4) {
    const double look_a = std::copysign(std::max(0.02, cfg.stop_lookahead_rad), wz_radps);
    const auto res = compute_safe_rotation(grid, current_pose, look_a, cfg);
    if (res.clamped) {
      return false;
    }
  }
  return true;
}

}  // namespace umeonigiri_grasp

#endif  // UMEONIGIRI_MOVEIT_CONFIG__MAP_SAFETY_HPP_
