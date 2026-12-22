// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/shortest_smooth_planner_core.hpp"
#include "planner_internal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <utility>
#include <vector>

namespace umeonigiri_autonomy {
namespace planner_detail {
}  // namespace planner_detail

using namespace planner_detail;

PlannerConfig SanitizePlannerConfig(PlannerConfig cfg) {
  auto finite_or = [](double v, double fallback) {
    return std::isfinite(v) ? v : fallback;
  };
  cfg.obstacle_cost = static_cast<uint8_t>(std::clamp<int>(cfg.obstacle_cost, 2, 254));
  cfg.safety_cost = static_cast<uint8_t>(
      std::clamp<int>(cfg.safety_cost, 1, static_cast<int>(cfg.obstacle_cost) - 1));
  cfg.cost_weight = std::clamp(finite_or(cfg.cost_weight, 0.35), 0.0, 1e4);
  cfg.goal_tolerance_m = std::clamp(finite_or(cfg.goal_tolerance_m, 0.25), 0.0, 5.0);
  cfg.sample_spacing_m = std::clamp(finite_or(cfg.sample_spacing_m, 0.05), 0.005, 1.0);
  cfg.min_turning_radius_m = std::clamp(finite_or(cfg.min_turning_radius_m, 0.0), 0.0, 10.0);
  cfg.smooth_iterations = std::clamp(cfg.smooth_iterations, 0, 10000);
  cfg.smooth_weight = std::clamp(finite_or(cfg.smooth_weight, 0.45), 0.0, 10.0);
  cfg.data_weight = std::clamp(finite_or(cfg.data_weight, 0.015), 0.0, 10.0);
  cfg.max_expansions = std::clamp(cfg.max_expansions, 1000, 10000000);
  return cfg;
}

PlanResult PlanShortestSmoothPath(
    const CostGridView& grid,
    const Point2D& start,
    const Point2D& goal,
    const PlannerConfig& raw_cfg,
    const std::function<bool()>& cancel_checker) {
  PlanResult result;
  if (!grid.data || grid.width <= 1 || grid.height <= 1 ||
      !std::isfinite(grid.resolution) || grid.resolution <= 1e-9 ||
      !std::isfinite(grid.origin_x) || !std::isfinite(grid.origin_y) ||
      !std::isfinite(start.x) || !std::isfinite(start.y) ||
      !std::isfinite(goal.x) || !std::isfinite(goal.y)) {
    return result;
  }
  const PlannerConfig cfg = SanitizePlannerConfig(raw_cfg);
  const std::size_t total_cells_check =
      static_cast<std::size_t>(grid.width) * static_cast<std::size_t>(grid.height);
  if (total_cells_check > static_cast<std::size_t>(std::numeric_limits<int32_t>::max())) {
    return result;
  }

  int sx = 0, sy = 0, gx = 0, gy = 0;
  if (!WorldToMap(grid, start.x, start.y, sx, sy) ||
      !WorldToMap(grid, goal.x, goal.y, gx, gy)) {
    return result;
  }

  const int max_snap_cells = std::max(1, std::min(512, std::max(grid.width, grid.height)));
  const double raw_snap = std::ceil(cfg.goal_tolerance_m / grid.resolution);
  const int snap_cells = static_cast<int>(
      std::clamp(raw_snap, 1.0, static_cast<double>(max_snap_cells)));
  if (!SnapToFreeCell(grid, sx, sy, snap_cells, cfg.obstacle_cost, cfg.allow_unknown) ||
      !SnapToFreeCell(grid, gx, gy, snap_cells, cfg.obstacle_cost, cfg.allow_unknown)) {
    return result;
  }

  std::vector<std::pair<int, int>> grid_path;
  if (LineOfSightClear(grid, sx, sy, gx, gy, cfg.safety_cost, cfg.allow_unknown)) {
    grid_path.emplace_back(sx, sy);
    if (sx != gx || sy != gy) {
      grid_path.emplace_back(gx, gy);
    }
  } else {
    if (!RunJpsSearch(grid, sx, sy, gx, gy, cfg, cancel_checker, grid_path,
                      result.expanded_nodes)) {
      return result;
    }
    StringPullGridPath(grid, cfg, grid_path);
  }
  const std::vector<Point2D> poly = BuildPathPolyline(grid, grid_path, start, goal, cfg);
  BuildSmoothedPoses(grid, poly, cfg, result);
  return result;
}

PlanResult PlanWithPathHysteresis(
    const CostGridView& grid,
    const Point2D& start,
    const Point2D& goal,
    const std::vector<Pose2D>& prev_poses,
    const Point2D& prev_goal,
    const PlannerConfig& raw_cfg,
    const std::function<bool()>& cancel_checker,
    double max_deviation_m,
    double switch_improvement_ratio) {
  if (!std::isfinite(start.x) || !std::isfinite(start.y) ||
      !std::isfinite(goal.x) || !std::isfinite(goal.y)) {
    return PlanResult{};
  }
  const PlannerConfig cfg = SanitizePlannerConfig(raw_cfg);
  const double safe_max_dev = std::isfinite(max_deviation_m) ? std::max(0.0, max_deviation_m) : 0.25;
  const double safe_switch_ratio =
      std::isfinite(switch_improvement_ratio) ? std::clamp(switch_improvement_ratio, 0.1, 1.0) : 0.90;
  const double goal_shift = std::hypot(goal.x - prev_goal.x, goal.y - prev_goal.y);
  if (prev_poses.size() >= 2 && std::isfinite(goal_shift) && goal_shift < 0.05 &&
      grid.data && grid.width > 1 && grid.height > 1 &&
      std::isfinite(grid.resolution) && grid.resolution > 1e-9 &&
      std::isfinite(grid.origin_x) && std::isfinite(grid.origin_y)) {
    // Find closest pose on previous path to current robot start.
    std::size_t best_idx = 0;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < prev_poses.size(); ++i) {
      if (!std::isfinite(prev_poses[i].x) || !std::isfinite(prev_poses[i].y)) {
        continue;
      }
      const double dx = prev_poses[i].x - start.x;
      const double dy = prev_poses[i].y - start.y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best_idx = i;
      }
    }

    if (best_d2 <= safe_max_dev * safe_max_dev && best_idx + 1 < prev_poses.size()) {
      // Verify the entire remaining tail is still collision-free on the live costmap.
      // Only invalidate on obstacle_cost (inscribed/lethal) so valid inflated-passage
      // paths do not trigger 1 Hz replan oscillation.
      bool tail_clear = true;
      std::size_t first_blocked = prev_poses.size();
      double rem_len = 0.0;
      int prev_mx = 0;
      int prev_my = 0;
      for (std::size_t i = best_idx; i < prev_poses.size(); ++i) {
        int mx = 0, my = 0;
        if (!std::isfinite(prev_poses[i].yaw) ||
            !WorldToMap(grid, prev_poses[i].x, prev_poses[i].y, mx, my)) {
          tail_clear = false;
          first_blocked = i;
          break;
        }
        const uint8_t c = CellCost(grid, mx, my);
        if (!IsTraversable(c, cfg.obstacle_cost, cfg.allow_unknown)) {
          tail_clear = false;
          first_blocked = i;
          break;
        }
        if (i > best_idx) {
          if ((std::abs(mx - prev_mx) > 1 || std::abs(my - prev_my) > 1) &&
              !LineOfSightClear(grid, prev_mx, prev_my, mx, my, cfg.obstacle_cost, cfg.allow_unknown)) {
            tail_clear = false;
            first_blocked = i;
            break;
          }
          const double sdx = prev_poses[i].x - prev_poses[i - 1].x;
          const double sdy = prev_poses[i].y - prev_poses[i - 1].y;
          rem_len += std::sqrt(sdx * sdx + sdy * sdy);
        }
        prev_mx = mx;
        prev_my = my;
      }

      if (tail_clear && rem_len > 0.02) {
        // Fast O(dist) straight-line shortcut check before considering a full replan.
        const double straight_lb = std::hypot(goal.x - start.x, goal.y - start.y);
        int smx = 0, smy = 0, gmx = 0, gmy = 0;
        if (straight_lb < rem_len * safe_switch_ratio - 0.15 &&
            WorldToMap(grid, start.x, start.y, smx, smy) &&
            WorldToMap(grid, goal.x, goal.y, gmx, gmy) &&
            LineOfSightClear(grid, smx, smy, gmx, gmy, cfg.safety_cost, cfg.allow_unknown)) {
          const PlanResult fresh = PlanShortestSmoothPath(grid, start, goal, cfg, cancel_checker);
          if (fresh.success && (fresh.path_length_m < rem_len * safe_switch_ratio - 0.15)) {
            return fresh;
          }
        } else if (rem_len > 1.5 && straight_lb < rem_len * 0.72) {
          // Only run a full exploratory replan when the cached tail is heavily detoured.
          const PlanResult fresh = PlanShortestSmoothPath(grid, start, goal, cfg, cancel_checker);
          if (fresh.success && (fresh.path_length_m < rem_len * safe_switch_ratio - 0.15)) {
            return fresh;
          }
        }
        PlanResult kept;
        kept.success = true;
        // Keep 1 pose behind best_idx only when that pose and connecting segment are verified obstacle-free.
        std::size_t start_idx = best_idx;
        if (best_idx > 0 && std::isfinite(prev_poses[best_idx - 1].yaw)) {
          int pmx = 0, pmy = 0, bmx = 0, bmy = 0;
          if (WorldToMap(grid, prev_poses[best_idx - 1].x, prev_poses[best_idx - 1].y, pmx, pmy) &&
              WorldToMap(grid, prev_poses[best_idx].x, prev_poses[best_idx].y, bmx, bmy) &&
              IsTraversable(CellCost(grid, pmx, pmy), cfg.obstacle_cost, cfg.allow_unknown) &&
              LineOfSightClear(grid, pmx, pmy, bmx, bmy, cfg.obstacle_cost, cfg.allow_unknown)) {
            start_idx = best_idx - 1;
          }
        }
        kept.poses.assign(prev_poses.begin() + static_cast<std::ptrdiff_t>(start_idx),
                          prev_poses.end());
        kept.path_length_m = rem_len;
        if (start_idx < best_idx) {
          kept.path_length_m += std::hypot(prev_poses[best_idx].x - prev_poses[best_idx - 1].x,
                                           prev_poses[best_idx].y - prev_poses[best_idx - 1].y);
        }
        kept.max_curvature_inv_m = ComputeMaxCurvature(kept.poses);
        return kept;
      }

      // Local repair: when a new obstacle blocks only a segment of the cached path,
      // route around it to a clear rejoin point ~1 m past the obstacle to avoid whole-path jumps.
      if (!tail_clear && first_blocked < prev_poses.size()) {
        double clear_dist_m = 0.0;
        std::size_t rejoin_idx = prev_poses.size();
        for (std::size_t i = first_blocked + 1; i < prev_poses.size(); ++i) {
          int mx = 0, my = 0;
          if (!std::isfinite(prev_poses[i].yaw) ||
              !WorldToMap(grid, prev_poses[i].x, prev_poses[i].y, mx, my)) {
            clear_dist_m = 0.0;
            continue;
          }
          const uint8_t c = CellCost(grid, mx, my);
          if (IsTraversable(c, cfg.safety_cost, cfg.allow_unknown)) {
            if (std::isfinite(prev_poses[i - 1].x) && std::isfinite(prev_poses[i - 1].y)) {
              clear_dist_m += std::hypot(prev_poses[i].x - prev_poses[i - 1].x,
                                         prev_poses[i].y - prev_poses[i - 1].y);
            }
            if (clear_dist_m >= 1.0) {
              rejoin_idx = i;
              break;
            }
          } else {
            clear_dist_m = 0.0;
          }
        }

        if (rejoin_idx + 10 < prev_poses.size()) {
          // Verify the remaining tail after rejoin_idx is completely obstacle-free.
          bool suffix_clear = true;
          int smx_prev = 0;
          int smy_prev = 0;
          for (std::size_t i = rejoin_idx; i < prev_poses.size(); ++i) {
            int mx = 0, my = 0;
            if (!std::isfinite(prev_poses[i].yaw) ||
                !WorldToMap(grid, prev_poses[i].x, prev_poses[i].y, mx, my) ||
                !IsTraversable(CellCost(grid, mx, my), cfg.obstacle_cost, cfg.allow_unknown)) {
              suffix_clear = false;
              break;
            }
            if (i > rejoin_idx &&
                (std::abs(mx - smx_prev) > 1 || std::abs(my - smy_prev) > 1) &&
                !LineOfSightClear(grid, smx_prev, smy_prev, mx, my, cfg.obstacle_cost, cfg.allow_unknown)) {
              suffix_clear = false;
              break;
            }
            smx_prev = mx;
            smy_prev = my;
          }
          if (suffix_clear) {
            const Point2D rejoin_pt{prev_poses[rejoin_idx].x, prev_poses[rejoin_idx].y};
            const double direct_to_rejoin = std::hypot(rejoin_pt.x - start.x, rejoin_pt.y - start.y);
            const PlanResult detour =
                PlanShortestSmoothPath(grid, start, rejoin_pt, cfg, cancel_checker);
            if (detour.success && detour.poses.size() >= 2 &&
                detour.path_length_m < std::max(2.5, 2.2 * direct_to_rejoin)) {
              const double end_yaw = detour.poses.back().yaw;
              const double rejoin_yaw = prev_poses[rejoin_idx].yaw;
              double yaw_diff = std::remainder(rejoin_yaw - end_yaw, 2.0 * 3.14159265358979323846);
              int dmx = 0, dmy = 0, rmx = 0, rmy = 0;
              const auto& next_pose = prev_poses[rejoin_idx + 1];
              const double join_gap = std::hypot(
                  next_pose.x - detour.poses.back().x, next_pose.y - detour.poses.back().y);
              const bool join_clear =
                  join_gap < 0.15 &&
                  WorldToMap(grid, detour.poses.back().x, detour.poses.back().y, dmx, dmy) &&
                  WorldToMap(grid, next_pose.x, next_pose.y, rmx, rmy) &&
                  LineOfSightClear(grid, dmx, dmy, rmx, rmy, cfg.safety_cost, cfg.allow_unknown);
              if (std::abs(yaw_diff) < 0.45 && join_clear) {
                PlanResult stitched;
                stitched.success = true;
                stitched.poses.reserve(detour.poses.size() + (prev_poses.size() - rejoin_idx));
                stitched.poses.insert(stitched.poses.end(), detour.poses.begin(), detour.poses.end());
                stitched.poses.insert(
                    stitched.poses.end(),
                    prev_poses.begin() + static_cast<std::ptrdiff_t>(rejoin_idx + 1),
                    prev_poses.end());
                double len = 0.0;
                for (std::size_t i = 1; i < stitched.poses.size(); ++i) {
                  len += std::hypot(stitched.poses[i].x - stitched.poses[i - 1].x,
                                    stitched.poses[i].y - stitched.poses[i - 1].y);
                }
                stitched.path_length_m = len;
                stitched.max_curvature_inv_m = ComputeMaxCurvature(stitched.poses);
                return stitched;
              }
            }
          }
        }
      }
    }
  }

  return PlanShortestSmoothPath(grid, start, goal, cfg, cancel_checker);
}

}  // namespace umeonigiri_autonomy
