// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/shortest_smooth_planner_core.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace umeonigiri_autonomy {
namespace {

constexpr uint8_t kUnknownCost = 255;
constexpr double kSqrt2 = 1.4142135623730950488;

inline bool InBounds(const CostGridView& g, int mx, int my) {
  return mx >= 0 && my >= 0 && mx < g.width && my < g.height;
}

inline uint8_t CellCost(const CostGridView& g, int mx, int my) {
  return g.data[static_cast<std::size_t>(my) * static_cast<std::size_t>(g.width) +
                static_cast<std::size_t>(mx)];
}

inline bool IsTraversable(uint8_t c, uint8_t limit, bool allow_unknown) {
  if (c == kUnknownCost) {
    return allow_unknown;
  }
  return c < limit;
}

inline bool WorldToMap(const CostGridView& g, double wx, double wy, int& mx, int& my) {
  if (g.resolution <= 1e-9) {
    return false;
  }
  mx = static_cast<int>(std::floor((wx - g.origin_x) / g.resolution));
  my = static_cast<int>(std::floor((wy - g.origin_y) / g.resolution));
  return InBounds(g, mx, my);
}

inline Point2D MapToWorld(const CostGridView& g, int mx, int my) {
  return {g.origin_x + (static_cast<double>(mx) + 0.5) * g.resolution,
          g.origin_y + (static_cast<double>(my) + 0.5) * g.resolution};
}

// Find nearest traversable cell within radius_cells if the requested cell is blocked.
bool SnapToFreeCell(const CostGridView& g, int& mx, int& my, int radius_cells,
                    uint8_t obstacle_cost, bool allow_unknown) {
  if (InBounds(g, mx, my) &&
      IsTraversable(CellCost(g, mx, my), obstacle_cost, allow_unknown)) {
    return true;
  }
  int best_x = -1;
  int best_y = -1;
  double best_score = std::numeric_limits<double>::infinity();
  for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
    for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
      const int nx = mx + dx;
      const int ny = my + dy;
      if (!InBounds(g, nx, ny)) {
        continue;
      }
      const int d2 = dx * dx + dy * dy;
      if (d2 > radius_cells * radius_cells) {
        continue;
      }
      const uint8_t c = CellCost(g, nx, ny);
      if (!IsTraversable(c, obstacle_cost, allow_unknown)) {
        continue;
      }
      const double cost_term = (c == kUnknownCost) ? 0.2 : (static_cast<double>(c) / 252.0);
      const double score = std::sqrt(static_cast<double>(d2)) + 0.5 * cost_term;
      if (score < best_score) {
        best_score = score;
        best_x = nx;
        best_y = ny;
      }
    }
  }
  if (best_x < 0) {
    return false;
  }
  mx = best_x;
  my = best_y;
  return true;
}

// Supercover grid line-of-sight check: verifies every cell touched by segment (x0,y0)-(x1,y1).
bool LineOfSightClear(const CostGridView& g, int x0, int y0, int x1, int y1,
                      uint8_t max_cost, bool allow_unknown) {
  int dx = std::abs(x1 - x0);
  int dy = std::abs(y1 - y0);
  const int sx = (x0 < x1) ? 1 : -1;
  const int sy = (y0 < y1) ? 1 : -1;
  int err = dx - dy;

  int x = x0;
  int y = y0;
  while (true) {
    if (!InBounds(g, x, y) || !IsTraversable(CellCost(g, x, y), max_cost, allow_unknown)) {
      return false;
    }
    if (x == x1 && y == y1) {
      return true;
    }
    const int e2 = 2 * err;
    const bool step_x = (e2 > -dy);
    const bool step_y = (e2 < dx);
    if (step_x && step_y) {
      // Diagonal move: also check both orthogonal neighbors to prevent corner clipping.
      if (!InBounds(g, x + sx, y) ||
          !IsTraversable(CellCost(g, x + sx, y), max_cost, allow_unknown) ||
          !InBounds(g, x, y + sy) ||
          !IsTraversable(CellCost(g, x, y + sy), max_cost, allow_unknown)) {
        return false;
      }
    }
    if (step_x) {
      err -= dy;
      x += sx;
    }
    if (step_y) {
      err += dx;
      y += sy;
    }
  }
}

std::vector<Point2D> ResamplePolyline(const std::vector<Point2D>& pts, double spacing) {
  if (pts.size() <= 1 || spacing <= 1e-6) {
    return pts;
  }
  std::vector<double> cum(pts.size(), 0.0);
  for (std::size_t i = 1; i < pts.size(); ++i) {
    cum[i] = cum[i - 1] + std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
  }
  const double total = cum.back();
  if (total <= 1e-6) {
    return {pts.front(), pts.back()};
  }
  const int segments = std::max(1, static_cast<int>(std::ceil(total / spacing)));
  const double step = total / static_cast<double>(segments);

  std::vector<Point2D> out;
  out.reserve(static_cast<std::size_t>(segments + 1));
  std::size_t idx = 0;
  for (int k = 0; k <= segments; ++k) {
    const double s = (k == segments) ? total : static_cast<double>(k) * step;
    while (idx + 1 < cum.size() && cum[idx + 1] < s) {
      ++idx;
    }
    if (idx + 1 >= pts.size()) {
      out.push_back(pts.back());
      continue;
    }
    const double seg_len = cum[idx + 1] - cum[idx];
    const double t = (seg_len > 1e-9) ? std::clamp((s - cum[idx]) / seg_len, 0.0, 1.0) : 0.0;
    out.push_back({pts[idx].x + t * (pts[idx + 1].x - pts[idx].x),
                   pts[idx].y + t * (pts[idx + 1].y - pts[idx].y)});
  }
  return out;
}

double ComputeMaxCurvature(const std::vector<Point2D>& pts) {
  if (pts.size() < 3) {
    return 0.0;
  }
  double max_k = 0.0;
  for (std::size_t i = 1; i + 1 < pts.size(); ++i) {
    const double ax = pts[i].x - pts[i - 1].x;
    const double ay = pts[i].y - pts[i - 1].y;
    const double bx = pts[i + 1].x - pts[i].x;
    const double by = pts[i + 1].y - pts[i].y;
    const double cx = pts[i + 1].x - pts[i - 1].x;
    const double cy = pts[i + 1].y - pts[i - 1].y;
    const double la = std::hypot(ax, ay);
    const double lb = std::hypot(bx, by);
    const double lc = std::hypot(cx, cy);
    const double denom = la * lb * lc;
    if (denom > 1e-9) {
      const double cross2 = std::abs(ax * by - ay * bx) * 2.0;
      max_k = std::max(max_k, cross2 / denom);
    }
  }
  return max_k;
}

}  // namespace

PlanResult PlanShortestSmoothPath(
    const CostGridView& grid,
    const Point2D& start,
    const Point2D& goal,
    const PlannerConfig& cfg,
    const std::function<bool()>& cancel_checker) {
  PlanResult result;
  if (!grid.data || grid.width <= 1 || grid.height <= 1 || grid.resolution <= 1e-9) {
    return result;
  }

  int sx = 0;
  int sy = 0;
  int gx = 0;
  int gy = 0;
  if (!WorldToMap(grid, start.x, start.y, sx, sy) ||
      !WorldToMap(grid, goal.x, goal.y, gx, gy)) {
    return result;
  }

  const int snap_cells = std::max(1, static_cast<int>(std::ceil(cfg.goal_tolerance_m / grid.resolution)));
  if (!SnapToFreeCell(grid, sx, sy, snap_cells, cfg.obstacle_cost, cfg.allow_unknown) ||
      !SnapToFreeCell(grid, gx, gy, snap_cells, cfg.obstacle_cost, cfg.allow_unknown)) {
    return result;
  }

  const std::size_t total_cells =
      static_cast<std::size_t>(grid.width) * static_cast<std::size_t>(grid.height);
  const auto to_idx = [&](int x, int y) -> int { return y * grid.width + x; };
  const int start_idx = to_idx(sx, sy);
  const int goal_idx = to_idx(gx, gy);

  // Fast path: direct line-of-sight from start to goal with full safety clearance.
  std::vector<std::pair<int, int>> grid_path;
  if (LineOfSightClear(grid, sx, sy, gx, gy, cfg.safety_cost, cfg.allow_unknown)) {
    grid_path.emplace_back(sx, sy);
    if (sx != gx || sy != gy) {
      grid_path.emplace_back(gx, gy);
    }
  } else {
    // 8-connected cost-aware A*.
    constexpr double kInf = std::numeric_limits<double>::infinity();
    std::vector<double> g_score(total_cells, kInf);
    std::vector<int> parent(total_cells, -1);
    std::vector<uint8_t> closed(total_cells, 0);

    struct Node {
      double f;
      int idx;
      bool operator>(const Node& o) const { return f > o.f; }
    };
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;

    const auto heuristic = [&](int x, int y) -> double {
      const double dx = static_cast<double>(std::abs(x - gx));
      const double dy = static_cast<double>(std::abs(y - gy));
      const double dmin = std::min(dx, dy);
      const double dmax = std::max(dx, dy);
      return dmax + (kSqrt2 - 1.0) * dmin;
    };

    g_score[static_cast<std::size_t>(start_idx)] = 0.0;
    open.push({heuristic(sx, sy), start_idx});

    static constexpr std::array<int, 8> kDx = {1, -1, 0, 0, 1, 1, -1, -1};
    static constexpr std::array<int, 8> kDy = {0, 0, 1, -1, 1, -1, 1, -1};
    static constexpr std::array<double, 8> kStep = {1.0, 1.0, 1.0, 1.0,
                                                    kSqrt2, kSqrt2, kSqrt2, kSqrt2};

    int expansions = 0;
    bool found = false;
    while (!open.empty()) {
      if (cancel_checker && (expansions & 1023) == 0 && cancel_checker()) {
        return result;
      }
      const Node cur = open.top();
      open.pop();
      if (closed[static_cast<std::size_t>(cur.idx)]) {
        continue;
      }
      closed[static_cast<std::size_t>(cur.idx)] = 1;
      if (cur.idx == goal_idx) {
        found = true;
        break;
      }
      if (++expansions > cfg.max_expansions) {
        break;
      }

      const int cx = cur.idx % grid.width;
      const int cy = cur.idx / grid.width;
      const double cur_g = g_score[static_cast<std::size_t>(cur.idx)];

      for (std::size_t dir = 0; dir < 8; ++dir) {
        const int nx = cx + kDx[dir];
        const int ny = cy + kDy[dir];
        if (!InBounds(grid, nx, ny)) {
          continue;
        }
        const int nidx = to_idx(nx, ny);
        if (closed[static_cast<std::size_t>(nidx)]) {
          continue;
        }
        const uint8_t c = CellCost(grid, nx, ny);
        if (!IsTraversable(c, cfg.obstacle_cost, cfg.allow_unknown)) {
          continue;
        }
        if (dir >= 4) {
          // Prevent diagonal squeeze between two obstacle cells.
          if (!IsTraversable(CellCost(grid, cx + kDx[dir], cy), cfg.obstacle_cost, cfg.allow_unknown) ||
              !IsTraversable(CellCost(grid, cx, cy + kDy[dir]), cfg.obstacle_cost, cfg.allow_unknown)) {
            continue;
          }
        }
        const double penalty = (c == kUnknownCost)
                                   ? 0.05
                                   : cfg.cost_weight * (static_cast<double>(c) / 252.0);
        const double ng = cur_g + kStep[dir] * (1.0 + penalty);
        if (ng < g_score[static_cast<std::size_t>(nidx)]) {
          g_score[static_cast<std::size_t>(nidx)] = ng;
          parent[static_cast<std::size_t>(nidx)] = cur.idx;
          open.push({ng + heuristic(nx, ny), nidx});
        }
      }
    }

    if (!found) {
      return result;
    }

    for (int cur = goal_idx; cur != -1; cur = parent[static_cast<std::size_t>(cur)]) {
      grid_path.emplace_back(cur % grid.width, cur / grid.width);
      if (cur == start_idx) {
        break;
      }
    }
    std::reverse(grid_path.begin(), grid_path.end());

    // Line-of-sight string pulling (Theta*-like Euclidean shortcutting).
    if (grid_path.size() > 2) {
      std::vector<std::pair<int, int>> pruned;
      pruned.push_back(grid_path.front());
      std::size_t anchor = 0;
      while (anchor + 1 < grid_path.size()) {
        std::size_t furthest = anchor + 1;
        // Binary/backward scan from goal to find the farthest visible waypoint.
        for (std::size_t cand = grid_path.size() - 1; cand > anchor + 1; --cand) {
          const uint8_t limit = std::max(
              cfg.safety_cost,
              std::max(CellCost(grid, grid_path[anchor].first, grid_path[anchor].second),
                       CellCost(grid, grid_path[cand].first, grid_path[cand].second)));
          const uint8_t capped_limit = std::min<uint8_t>(limit, cfg.obstacle_cost);
          if (LineOfSightClear(grid, grid_path[anchor].first, grid_path[anchor].second,
                               grid_path[cand].first, grid_path[cand].second,
                               capped_limit, cfg.allow_unknown)) {
            furthest = cand;
            break;
          }
        }
        pruned.push_back(grid_path[furthest]);
        anchor = furthest;
      }
      grid_path = std::move(pruned);
    }
  }

  // Convert to world coordinates using exact start/goal endpoints when safe.
  std::vector<Point2D> poly;
  poly.reserve(grid_path.size());
  for (std::size_t i = 0; i < grid_path.size(); ++i) {
    poly.push_back(MapToWorld(grid, grid_path[i].first, grid_path[i].second));
  }
  if (!poly.empty()) {
    int mx = 0, my = 0;
    if (WorldToMap(grid, start.x, start.y, mx, my) &&
        IsTraversable(CellCost(grid, mx, my), cfg.obstacle_cost, cfg.allow_unknown)) {
      poly.front() = start;
    }
    if (WorldToMap(grid, goal.x, goal.y, mx, my) &&
        IsTraversable(CellCost(grid, mx, my), cfg.obstacle_cost, cfg.allow_unknown)) {
      poly.back() = goal;
    }
  }

  // Push sharp wall-hugging corner vertices slightly outward into free space before smoothing
  // so corners can round into low-curvature arcs instead of pinning against obstacle cells.
  if (poly.size() >= 3) {
    for (std::size_t i = 1; i + 1 < poly.size(); ++i) {
      const double ax = poly[i].x - poly[i - 1].x;
      const double ay = poly[i].y - poly[i - 1].y;
      const double bx = poly[i + 1].x - poly[i].x;
      const double by = poly[i + 1].y - poly[i].y;
      const double la = std::hypot(ax, ay);
      const double lb = std::hypot(bx, by);
      if (la < 1e-6 || lb < 1e-6) continue;
      // Bisector pointing toward the exterior of the turn.
      const double ex = (ax / la) - (bx / lb);
      const double ey = (ay / la) - (by / lb);
      const double le = std::hypot(ex, ey);
      if (le < 0.2) continue;
      const double ux = ex / le;
      const double uy = ey / le;
      // Step outward up to 0.18 m if free.
      for (double dist = 0.18; dist >= 0.04; dist -= 0.04) {
        const double cx = poly[i].x + ux * dist;
        const double cy = poly[i].y + uy * dist;
        int mx = 0, my = 0;
        if (WorldToMap(grid, cx, cy, mx, my) &&
            IsTraversable(CellCost(grid, mx, my), cfg.safety_cost, cfg.allow_unknown)) {
          poly[i] = {cx, cy};
          break;
        }
      }
    }
  }

  // Dense resampling followed by collision-guarded Laplacian corner smoothing.
  std::vector<Point2D> dense = ResamplePolyline(poly, cfg.sample_spacing_m);
  if (dense.size() >= 3 && cfg.smooth_iterations > 0) {
    const std::vector<Point2D> orig = dense;
    std::vector<Point2D> next = dense;
    for (int iter = 0; iter < cfg.smooth_iterations; ++iter) {
      double max_move = 0.0;
      for (std::size_t i = 1; i + 1 < dense.size(); ++i) {
        const double sx_term = dense[i - 1].x + dense[i + 1].x - 2.0 * dense[i].x;
        const double sy_term = dense[i - 1].y + dense[i + 1].y - 2.0 * dense[i].y;
        const double dx_term = orig[i].x - dense[i].x;
        const double dy_term = orig[i].y - dense[i].y;

        const double nx = dense[i].x + cfg.smooth_weight * sx_term + cfg.data_weight * dx_term;
        const double ny = dense[i].y + cfg.smooth_weight * sy_term + cfg.data_weight * dy_term;

        int cur_mx = 0, cur_my = 0, new_mx = 0, new_my = 0;
        if (!WorldToMap(grid, nx, ny, new_mx, new_my)) {
          next[i] = dense[i];
          continue;
        }
        const uint8_t new_c = CellCost(grid, new_mx, new_my);
        uint8_t cur_c = 0;
        if (WorldToMap(grid, dense[i].x, dense[i].y, cur_mx, cur_my)) {
          cur_c = CellCost(grid, cur_mx, cur_my);
        }
        const uint8_t allowed = std::min<uint8_t>(
            cfg.obstacle_cost,
            std::max<uint8_t>(cfg.safety_cost, (cur_c == kUnknownCost ? 0 : cur_c)));
        if (!IsTraversable(new_c, allowed, cfg.allow_unknown)) {
          next[i] = dense[i];
          continue;
        }
        max_move = std::max(max_move, std::hypot(nx - dense[i].x, ny - dense[i].y));
        next[i] = {nx, ny};
      }
      dense.swap(next);
      if (max_move < 1e-4) {
        break;
      }
    }
    dense = ResamplePolyline(dense, cfg.sample_spacing_m);
  }

  // Assign smooth tangent headings and compute summary metrics.
  result.poses.reserve(dense.size());
  double total_len = 0.0;
  for (std::size_t i = 0; i < dense.size(); ++i) {
    if (i > 0) {
      total_len += std::hypot(dense[i].x - dense[i - 1].x, dense[i].y - dense[i - 1].y);
    }
    double yaw = 0.0;
    if (dense.size() >= 2) {
      const std::size_t i0 = (i == 0) ? 0 : i - 1;
      const std::size_t i1 = (i + 1 < dense.size()) ? i + 1 : dense.size() - 1;
      yaw = std::atan2(dense[i1].y - dense[i0].y, dense[i1].x - dense[i0].x);
    }
    result.poses.push_back({dense[i].x, dense[i].y, yaw});
  }
  result.path_length_m = total_len;
  result.max_curvature_inv_m = ComputeMaxCurvature(dense);
  result.success = !result.poses.empty();
  return result;
}

}  // namespace umeonigiri_autonomy
