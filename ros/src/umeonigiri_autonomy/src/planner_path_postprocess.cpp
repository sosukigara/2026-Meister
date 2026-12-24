// SPDX-License-Identifier: MIT
#include "planner_internal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace umeonigiri_autonomy {
namespace planner_detail {

void StringPullGridPath(const CostGridView& grid, const PlannerConfig& cfg,
                        std::vector<std::pair<int, int>>& grid_path) {
    // Expand sparse JPS jump points to dense 1-cell steps so string pulling can cut
    // corners at any intermediate cell instead of being trapped on L-shaped jump vertices.
    if (grid_path.size() >= 2) {
      std::vector<std::pair<int, int>> dense;
      dense.reserve(grid_path.size() * 8);
      dense.push_back(grid_path.front());
      for (std::size_t i = 1; i < grid_path.size(); ++i) {
        int x = grid_path[i - 1].first;
        int y = grid_path[i - 1].second;
        const int tx = grid_path[i].first;
        const int ty = grid_path[i].second;
        const int dx = (tx > x) ? 1 : ((tx < x) ? -1 : 0);
        const int dy = (ty > y) ? 1 : ((ty < y) ? -1 : 0);
        while (x != tx || y != ty) {
          if (x != tx) x += dx;
          if (y != ty) y += dy;
          dense.emplace_back(x, y);
        }
      }

      auto run_string_pull = [&](const std::vector<std::pair<int, int>>& pts) {
        std::vector<std::pair<int, int>> pruned;
        pruned.reserve(16);
        pruned.push_back(pts.front());
        std::size_t anchor = 0;
        while (anchor + 1 < pts.size()) {
          std::size_t furthest = anchor + 1;
          for (std::size_t cand = pts.size() - 1; cand > anchor + 1; --cand) {
            if (LineOfSightClear(grid, pts[anchor].first, pts[anchor].second,
                                 pts[cand].first, pts[cand].second,
                                 cfg.safety_cost, cfg.allow_unknown)) {
              furthest = cand;
              break;
            }
          }
          if (furthest == anchor + 1) {
            for (std::size_t cand = pts.size() - 1; cand > anchor + 1; --cand) {
              if (LineOfSightClear(grid, pts[anchor].first, pts[anchor].second,
                                   pts[cand].first, pts[cand].second,
                                   cfg.obstacle_cost, cfg.allow_unknown)) {
                furthest = cand;
                break;
              }
            }
          }
          pruned.push_back(pts[furthest]);
          anchor = furthest;
        }
        return pruned;
      };

      auto poly_grid_len = [](const std::vector<std::pair<int, int>>& pts) {
        double len = 0.0;
        for (std::size_t i = 1; i < pts.size(); ++i) {
          len += std::hypot(static_cast<double>(pts[i].first - pts[i - 1].first),
                            static_cast<double>(pts[i].second - pts[i - 1].second));
        }
        return len;
      };

      auto fwd = run_string_pull(dense);
      std::reverse(dense.begin(), dense.end());
      auto bwd = run_string_pull(dense);
      std::reverse(bwd.begin(), bwd.end());
      grid_path = (poly_grid_len(bwd) + 1e-6 < poly_grid_len(fwd))
                      ? std::move(bwd)
                      : std::move(fwd);
    }
}
std::vector<Point2D> BuildPathPolyline(const CostGridView& grid,
                                        const std::vector<std::pair<int, int>>& grid_path,
                                        const Point2D& start, const Point2D& goal,
                                        const PlannerConfig& cfg) {
  // Convert to world coordinates using exact start/goal endpoints when safe.
  std::vector<Point2D> poly;
  poly.reserve(grid_path.size());
  for (const auto& pt : grid_path) {
    poly.push_back(MapToWorld(grid, pt.first, pt.second));
  }
  if (!poly.empty()) {
    int mx = 0, my = 0;
    const bool start_safe = WorldToMap(grid, start.x, start.y, mx, my) &&
                            IsTraversable(CellCost(grid, mx, my), cfg.obstacle_cost, cfg.allow_unknown);
    const bool goal_safe = WorldToMap(grid, goal.x, goal.y, mx, my) &&
                           IsTraversable(CellCost(grid, mx, my), cfg.obstacle_cost, cfg.allow_unknown);
    if (poly.size() == 1 && start_safe && goal_safe &&
        std::hypot(goal.x - start.x, goal.y - start.y) > 1e-4) {
      poly[0] = start;
      poly.push_back(goal);
    } else {
      if (start_safe) {
        poly.front() = start;
      }
      if (goal_safe) {
        poly.back() = goal;
      }
    }
  }

  // Prune short start/goal hook segments created by snapping exact endpoints to grid centers
  // while preserving safety_cost clearance so endpoints are not pulled into wall-inflation cells.
  auto line_safe_hook = [&](const Point2D& a, const Point2D& b) -> bool {
    int ax = 0, ay = 0, bx = 0, by = 0;
    return WorldToMap(grid, a.x, a.y, ax, ay) &&
           WorldToMap(grid, b.x, b.y, bx, by) &&
           LineOfSightClear(grid, ax, ay, bx, by, cfg.safety_cost, cfg.allow_unknown);
  };
  while (poly.size() >= 3) {
    const double d_start = std::hypot(poly[1].x - poly[0].x, poly[1].y - poly[0].y);
    if (d_start < 0.16 && line_safe_hook(poly[0], poly[2])) {
      poly.erase(poly.begin() + 1);
      continue;
    }
    const std::size_t k = poly.size();
    const double d_end = std::hypot(poly[k - 1].x - poly[k - 2].x, poly[k - 1].y - poly[k - 2].y);
    if (d_end < 0.16 && line_safe_hook(poly[k - 3], poly[k - 1])) {
      poly.erase(poly.end() - 2);
      continue;
    }
    break;
  }
  // Remove any remaining interior micro-kinks (< 6 cm) when direct line-of-sight is safe.
  for (std::size_t i = 1; i + 1 < poly.size();) {
    const double d_prev = std::hypot(poly[i].x - poly[i - 1].x, poly[i].y - poly[i - 1].y);
    const double d_next = std::hypot(poly[i + 1].x - poly[i].x, poly[i + 1].y - poly[i].y);
    if ((d_prev < 0.06 || d_next < 0.06) && line_safe_hook(poly[i - 1], poly[i + 1])) {
      poly.erase(poly.begin() + static_cast<std::ptrdiff_t>(i));
    } else {
      ++i;
    }
  }

  CollapseChamferedCorners(grid, poly, cfg.safety_cost, cfg.allow_unknown);

  // Rubber-band vertex tightening: slide intermediate vertices toward the chord connecting
  // their neighbors while preserving safety_cost line-of-sight to approach Euclidean optimum.
  auto line_safe_world = [&](const Point2D& a, const Point2D& b) -> bool {
    int ax = 0, ay = 0, bx = 0, by = 0;
    return WorldToMap(grid, a.x, a.y, ax, ay) &&
           WorldToMap(grid, b.x, b.y, bx, by) &&
           LineOfSightClear(grid, ax, ay, bx, by, cfg.safety_cost, cfg.allow_unknown);
  };
  for (int pass = 0; pass < 3 && poly.size() >= 3; ++pass) {
    bool moved = false;
    for (std::size_t i = 1; i + 1 < poly.size();) {
      if (line_safe_world(poly[i - 1], poly[i + 1])) {
        poly.erase(poly.begin() + static_cast<std::ptrdiff_t>(i));
        moved = true;
        continue;
      }
      // Only tighten vertices whose incident segments already satisfy safety_cost.
      if (!line_safe_world(poly[i - 1], poly[i]) || !line_safe_world(poly[i], poly[i + 1])) {
        ++i;
        continue;
      }
      const double cx = poly[i + 1].x - poly[i - 1].x;
      const double cy = poly[i + 1].y - poly[i - 1].y;
      const double c2 = cx * cx + cy * cy;
      if (c2 < 1e-6) {
        ++i;
        continue;
      }
      const double t_proj = std::clamp(
          ((poly[i].x - poly[i - 1].x) * cx + (poly[i].y - poly[i - 1].y) * cy) / c2,
          0.05, 0.95);
      const Point2D target{poly[i - 1].x + t_proj * cx, poly[i - 1].y + t_proj * cy};
      const double pull_dist = std::hypot(target.x - poly[i].x, target.y - poly[i].y);
      if (pull_dist < 0.02) {
        ++i;
        continue;
      }
      double lo = 0.0;
      double hi = 1.0;
      double best_alpha = 0.0;
      for (int it = 0; it < 6; ++it) {
        const double mid = 0.5 * (lo + hi);
        const Point2D cand{poly[i].x + mid * (target.x - poly[i].x),
                           poly[i].y + mid * (target.y - poly[i].y)};
        if (line_safe_world(poly[i - 1], cand) && line_safe_world(cand, poly[i + 1])) {
          best_alpha = mid;
          lo = mid;
        } else {
          hi = mid;
        }
      }
      if (best_alpha > 0.02) {
        poly[i].x += best_alpha * (target.x - poly[i].x);
        poly[i].y += best_alpha * (target.y - poly[i].y);
        moved = true;
      }
      ++i;
    }
    if (!moved) break;
  }

  // Push only wall-hugging corner vertices slightly outward; open-space corners stay tight.
  if (poly.size() >= 3) {
    const uint8_t push_threshold = static_cast<uint8_t>(cfg.safety_cost / 2);
    auto near_obstacle_or_high_cost = [&](int mx, int my) -> bool {
      for (int dy = -2; dy <= 2; ++dy) {
        for (int dx = -2; dx <= 2; ++dx) {
          const int nx = mx + dx;
          const int ny = my + dy;
          if (!InBounds(grid, nx, ny)) continue;
          const uint8_t c = CellCost(grid, nx, ny);
          if (c != kUnknownCost && c >= push_threshold) {
            return true;
          }
        }
      }
      return false;
    };
    for (std::size_t i = 1; i + 1 < poly.size(); ++i) {
      // Preserve start continuity on replan: never laterally push vertices near robot start.
      if (std::hypot(poly[i].x - poly[0].x, poly[i].y - poly[0].y) < 0.5) continue;
      int vmx = 0, vmy = 0;
      if (!WorldToMap(grid, poly[i].x, poly[i].y, vmx, vmy)) continue;
      if (!near_obstacle_or_high_cost(vmx, vmy)) continue;

      const double ax = poly[i].x - poly[i - 1].x;
      const double ay = poly[i].y - poly[i - 1].y;
      const double bx = poly[i + 1].x - poly[i].x;
      const double by = poly[i + 1].y - poly[i].y;
      const double la = std::sqrt(ax * ax + ay * ay);
      const double lb = std::sqrt(bx * bx + by * by);
      if (la < 0.35 || lb < 0.35) continue;
      const double ex = (ax / la) - (bx / lb);
      const double ey = (ay / la) - (by / lb);
      const double le = std::sqrt(ex * ex + ey * ey);
      if (le < 0.2) continue;
      const double ux = ex / le;
      const double uy = ey / le;
      int pmx = 0, pmy = 0, nmx = 0, nmy = 0;
      const bool have_neighbors =
          WorldToMap(grid, poly[i - 1].x, poly[i - 1].y, pmx, pmy) &&
          WorldToMap(grid, poly[i + 1].x, poly[i + 1].y, nmx, nmy);
      uint8_t best_cost = CellCost(grid, vmx, vmy);
      Point2D best_pt = poly[i];
      bool found_better = false;
      // Search from largest outward push (0.16 m) down to 0.04 m so binary/uninflated corners
      // keep full clearance while narrow inflated corridors settle at the lowest-cost offset.
      for (double dist = 0.16; dist >= 0.04 - 1e-9; dist -= 0.04) {
        const double cx = poly[i].x + ux * dist;
        const double cy = poly[i].y + uy * dist;
        int mx = 0, my = 0;
        if (!WorldToMap(grid, cx, cy, mx, my)) {
          continue;
        }
        const uint8_t cand_cost = CellCost(grid, mx, my);
        const uint8_t los_limit =
            IsTraversable(best_cost, cfg.safety_cost, cfg.allow_unknown)
                ? cfg.safety_cost
                : cfg.obstacle_cost;
        if (IsTraversable(cand_cost, cfg.safety_cost, cfg.allow_unknown) &&
            (!have_neighbors ||
             (LineOfSightClear(grid, pmx, pmy, mx, my, los_limit, cfg.allow_unknown) &&
              LineOfSightClear(grid, mx, my, nmx, nmy, los_limit, cfg.allow_unknown)))) {
          const uint8_t eff_cost = (cand_cost == kUnknownCost) ? 0 : cand_cost;
          const uint8_t eff_best = (best_cost == kUnknownCost) ? 0 : best_cost;
          if (!found_better || eff_cost < eff_best) {
            best_cost = cand_cost;
            best_pt = {cx, cy};
            found_better = true;
            if (eff_cost == 0) {
              break;
            }
          }
        }
      }
      if (found_better) {
        poly[i] = best_pt;
      }
    }
  }

  return poly;
}

}  // namespace planner_detail
}  // namespace umeonigiri_autonomy
