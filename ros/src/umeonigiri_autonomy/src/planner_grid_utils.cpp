// SPDX-License-Identifier: MIT
#include "planner_internal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace umeonigiri_autonomy {
namespace planner_detail {

bool SnapToFreeCell(const CostGridView& g, int& mx, int& my, int radius_cells,
                    uint8_t obstacle_cost, bool allow_unknown) {
  if (IsPassable(g, mx, my, obstacle_cost, allow_unknown)) {
    return true;
  }
  int best_x = -1;
  int best_y = -1;
  double best_score = std::numeric_limits<double>::infinity();
  const int r2 = radius_cells * radius_cells;
  for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
    for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
      const int d2 = dx * dx + dy * dy;
      if (d2 > r2) {
        continue;
      }
      const int nx = mx + dx;
      const int ny = my + dy;
      if (!InBounds(g, nx, ny)) {
        continue;
      }
      const uint8_t c = CellCost(g, nx, ny);
      if (!IsTraversable(c, obstacle_cost, allow_unknown)) {
        continue;
      }
      const double cost_term = (c == kUnknownCost) ? 0.2 : (static_cast<double>(c) * (1.0 / 252.0));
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
      if (!IsPassable(g, x + sx, y, max_cost, allow_unknown) ||
          !IsPassable(g, x, y + sy, max_cost, allow_unknown)) {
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

// Cost-accumulating cardinal JPS jump using 8-byte SWAR zero-skip and direct pointer strides.
int32_t JumpCardinal(const CostGridView& g, int x, int y, int dx, int dy,
                            int gx, int gy, uint8_t obs, uint8_t branch_cost, bool allow_unk,
                            float cost_scale, float& pen_out) {
  const int w = g.width;
  const int h = g.height;
  const uint8_t* data = g.data;
  float pen = 0.0f;
  if (dx != 0) {
    const std::ptrdiff_t row_base = static_cast<std::ptrdiff_t>(y) * w;
    const bool has_up = (y + 1 < h);
    const bool has_dn = (y > 0);
    const uint8_t* row = data + row_base;
    const uint8_t* row_up = has_up ? (row + w) : nullptr;
    const uint8_t* row_dn = has_dn ? (row - w) : nullptr;
    const bool goal_on_row = (y == gy);
    bool prev_up_obs = has_up && !IsTraversable(row_up[x], branch_cost, allow_unk);
    bool prev_dn_obs = has_dn && !IsTraversable(row_dn[x], branch_cost, allow_unk);
    while (true) {
      // 8-byte SWAR fast skip across uniform zero-cost free corridors.
      if (!prev_up_obs && !prev_dn_obs) {
        if (dx > 0) {
          while (x + 8 < w && (!goal_on_row || gx <= x || gx > x + 8)) {
            uint64_t m = 0, mu = 0, md = 0;
            std::memcpy(&m, row + x + 1, 8);
            if (has_up) std::memcpy(&mu, row_up + x + 1, 8);
            if (has_dn) std::memcpy(&md, row_dn + x + 1, 8);
            if ((m | mu | md) != 0) {
              break;
            }
            x += 8;
          }
        } else {
          while (x >= 8 && (!goal_on_row || gx >= x || gx < x - 8)) {
            uint64_t m = 0, mu = 0, md = 0;
            std::memcpy(&m, row + x - 8, 8);
            if (has_up) std::memcpy(&mu, row_up + x - 8, 8);
            if (has_dn) std::memcpy(&md, row_dn + x - 8, 8);
            if ((m | mu | md) != 0) {
              break;
            }
            x -= 8;
          }
        }
      }
      x += dx;
      if (static_cast<unsigned>(x) >= static_cast<unsigned>(w)) {
        return -1;
      }
      const uint8_t c = row[x];
      if (!IsTraversable(c, obs, allow_unk)) {
        return -1;
      }
      if (c != 0) {
        pen += (c == kUnknownCost) ? 0.05f : (cost_scale * static_cast<float>(c));
      }
      if (goal_on_row && x == gx) {
        pen_out = pen;
        return static_cast<int32_t>(row_base + x);
      }
      const bool cur_up_pass = has_up && IsTraversable(row_up[x], branch_cost, allow_unk);
      const bool cur_dn_pass = has_dn && IsTraversable(row_dn[x], branch_cost, allow_unk);
      if ((prev_up_obs && cur_up_pass) || (prev_dn_obs && cur_dn_pass)) {
        pen_out = pen;
        return static_cast<int32_t>(row_base + x);
      }
      prev_up_obs = has_up && !cur_up_pass;
      prev_dn_obs = has_dn && !cur_dn_pass;
    }
  } else {
    const bool goal_on_col = (x == gx);
    const std::ptrdiff_t stride = static_cast<std::ptrdiff_t>(dy) * w;
    std::ptrdiff_t idx = static_cast<std::ptrdiff_t>(y) * w + x;
    if (x > 0 && x + 1 < w) {
      bool prev_rt_obs = !IsTraversable(data[idx + 1], branch_cost, allow_unk);
      bool prev_lt_obs = !IsTraversable(data[idx - 1], branch_cost, allow_unk);
      while (true) {
        y += dy;
        if (static_cast<unsigned>(y) >= static_cast<unsigned>(h)) {
          return -1;
        }
        idx += stride;
        const uint8_t c = data[idx];
        if (!prev_rt_obs && !prev_lt_obs && (c | data[idx + 1] | data[idx - 1]) == 0 &&
            !(goal_on_col && y == gy)) {
          continue;
        }
        if (!IsTraversable(c, obs, allow_unk)) {
          return -1;
        }
        if (c != 0) {
          pen += (c == kUnknownCost) ? 0.05f : (cost_scale * static_cast<float>(c));
        }
        if (goal_on_col && y == gy) {
          pen_out = pen;
          return static_cast<int32_t>(idx);
        }
        const bool cur_rt_pass = IsTraversable(data[idx + 1], branch_cost, allow_unk);
        const bool cur_lt_pass = IsTraversable(data[idx - 1], branch_cost, allow_unk);
        if ((prev_rt_obs && cur_rt_pass) || (prev_lt_obs && cur_lt_pass)) {
          pen_out = pen;
          return static_cast<int32_t>(idx);
        }
        prev_rt_obs = !cur_rt_pass;
        prev_lt_obs = !cur_lt_pass;
      }
    }
    const bool has_rt = (x + 1 < w);
    const bool has_lt = (x > 0);
    bool prev_rt_obs = has_rt && !IsTraversable(data[idx + 1], branch_cost, allow_unk);
    bool prev_lt_obs = has_lt && !IsTraversable(data[idx - 1], branch_cost, allow_unk);
    while (true) {
      y += dy;
      if (static_cast<unsigned>(y) >= static_cast<unsigned>(h)) {
        return -1;
      }
      idx += stride;
      const uint8_t c = data[idx];
      if (!IsTraversable(c, obs, allow_unk)) {
        return -1;
      }
      if (c != 0) {
        pen += (c == kUnknownCost) ? 0.05f : (cost_scale * static_cast<float>(c));
      }
      if (goal_on_col && y == gy) {
        pen_out = pen;
        return static_cast<int32_t>(idx);
      }
      const bool cur_rt_pass = has_rt && IsTraversable(data[idx + 1], branch_cost, allow_unk);
      const bool cur_lt_pass = has_lt && IsTraversable(data[idx - 1], branch_cost, allow_unk);
      if ((prev_rt_obs && cur_rt_pass) || (prev_lt_obs && cur_lt_pass)) {
        pen_out = pen;
        return static_cast<int32_t>(idx);
      }
      prev_rt_obs = has_rt && !cur_rt_pass;
      prev_lt_obs = has_lt && !cur_lt_pass;
    }
  }
}

// Collapse closely-spaced chamfer vertices around rounded obstacle corners into a single
// intersection vertex so one large-radius G2 fillet rounds the corner smoothly.
void CollapseChamferedCorners(const CostGridView& grid, std::vector<Point2D>& poly,
                              uint8_t obstacle_cost, bool allow_unknown) {
  bool changed = true;
  int pass = 0;
  while (changed && poly.size() >= 4 && pass < 6) {
    changed = false;
    ++pass;
    for (std::size_t i = 1; i + 2 < poly.size(); ++i) {
      const double seg_dx = poly[i + 1].x - poly[i].x;
      const double seg_dy = poly[i + 1].y - poly[i].y;
      const double seg_len = std::sqrt(seg_dx * seg_dx + seg_dy * seg_dy);
      if (seg_len > 0.55) {
        continue;
      }
      const double d1x = poly[i].x - poly[i - 1].x;
      const double d1y = poly[i].y - poly[i - 1].y;
      const double d2x = poly[i + 2].x - poly[i + 1].x;
      const double d2y = poly[i + 2].y - poly[i + 1].y;
      const double l1 = std::sqrt(d1x * d1x + d1y * d1y);
      const double l2 = std::sqrt(d2x * d2x + d2y * d2y);
      if (l1 < 1e-6 || l2 < 1e-6) {
        continue;
      }
      // Require both turns to bend in the same direction (convex corner chamfer).
      const double c1 = d1x * seg_dy - d1y * seg_dx;
      const double c2 = seg_dx * d2y - seg_dy * d2x;
      if (c1 * c2 <= 0.0) {
        continue;
      }
      const double u1x = d1x / l1, u1y = d1y / l1;
      const double u2x = d2x / l2, u2y = d2y / l2;
      const double det = u1x * u2y - u1y * u2x;
      if (std::abs(det) < 0.15) {
        continue;
      }
      // Intersect ray poly[i] + t1*u1 with poly[i+1] - t2*u2.
      const double rhs_x = poly[i + 1].x - poly[i].x;
      const double rhs_y = poly[i + 1].y - poly[i].y;
      const double t1 = (rhs_x * u2y - rhs_y * u2x) / det;
      const double t2 = (u1x * rhs_y - u1y * rhs_x) / det;
      if (t1 < 0.0 || t1 > 0.65 || t2 < 0.0 || t2 > 0.65) {
        continue;
      }
      const Point2D apex{poly[i].x + t1 * u1x, poly[i].y + t1 * u1y};
      int amx = 0, amy = 0, pmx = 0, pmy = 0, nmx = 0, nmy = 0;
      if (!WorldToMap(grid, apex.x, apex.y, amx, amy) ||
          !WorldToMap(grid, poly[i - 1].x, poly[i - 1].y, pmx, pmy) ||
          !WorldToMap(grid, poly[i + 2].x, poly[i + 2].y, nmx, nmy)) {
        continue;
      }
      if (IsTraversable(CellCost(grid, amx, amy), obstacle_cost, allow_unknown) &&
          LineOfSightClear(grid, pmx, pmy, amx, amy, obstacle_cost, allow_unknown) &&
          LineOfSightClear(grid, amx, amy, nmx, nmy, obstacle_cost, allow_unknown)) {
        poly[i] = apex;
        poly.erase(poly.begin() + static_cast<std::ptrdiff_t>(i + 1));
        changed = true;
        break;
      }
    }
  }
}

double ComputeMaxCurvature(const std::vector<Pose2D>& poses) {
  if (poses.size() < 3) {
    return 0.0;
  }
  double max_k2 = 0.0;
  for (std::size_t i = 1; i + 1 < poses.size(); ++i) {
    const double ax = poses[i].x - poses[i - 1].x;
    const double ay = poses[i].y - poses[i - 1].y;
    const double bx = poses[i + 1].x - poses[i].x;
    const double by = poses[i + 1].y - poses[i].y;
    const double cx = poses[i + 1].x - poses[i - 1].x;
    const double cy = poses[i + 1].y - poses[i - 1].y;
    const double denom2 = (ax * ax + ay * ay) * (bx * bx + by * by) * (cx * cx + cy * cy);
    if (denom2 > 1e-18) {
      const double cross2 = (ax * by - ay * bx) * 2.0;
      max_k2 = std::max(max_k2, (cross2 * cross2) / denom2);
    }
  }
  return std::sqrt(max_k2);
}


}  // namespace planner_detail
}  // namespace umeonigiri_autonomy
