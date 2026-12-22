// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/shortest_smooth_planner_core.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <utility>
#include <vector>

namespace umeonigiri_autonomy {
namespace {

constexpr uint8_t kUnknownCost = 255;
constexpr float kSqrt2F = 1.4142135623730950488f;
constexpr float kDiagDiffF = kSqrt2F - 1.0f;

// Reusable O(1)-reset workspace avoids per-plan heap allocation and O(W*H) zeroing.
struct HeapNode {
  float f;
  int32_t idx;
};

struct PlannerWorkspace {
  std::vector<float> g_score;
  std::vector<int32_t> parent;
  std::vector<uint32_t> visited_stamp;
  std::vector<uint32_t> closed_stamp;
  std::vector<HeapNode> heap;
  uint32_t stamp{0};

  void Prepare(std::size_t n) {
    if (g_score.size() < n) {
      g_score.resize(n);
      parent.resize(n);
      visited_stamp.assign(n, 0);
      closed_stamp.assign(n, 0);
      stamp = 1;
    } else {
      ++stamp;
      if (stamp == 0) {
        std::fill(visited_stamp.begin(), visited_stamp.end(), 0);
        std::fill(closed_stamp.begin(), closed_stamp.end(), 0);
        stamp = 1;
      }
    }
    heap.clear();
  }

  // 4-ary min-heap minimizes cache misses and tree height compared to std::priority_queue.
  inline void Push(float f, int32_t idx) {
    std::size_t pos = heap.size();
    heap.push_back({f, idx});
    while (pos > 0) {
      const std::size_t par = (pos - 1) >> 2;
      if (heap[par].f <= f) {
        break;
      }
      heap[pos] = heap[par];
      pos = par;
    }
    heap[pos] = {f, idx};
  }

  inline HeapNode Pop() {
    const HeapNode top = heap[0];
    const HeapNode last = heap.back();
    heap.pop_back();
    const std::size_t n = heap.size();
    if (n > 0) {
      std::size_t pos = 0;
      while (true) {
        const std::size_t c0 = (pos << 2) + 1;
        if (c0 >= n) {
          break;
        }
        std::size_t best = c0;
        const std::size_t c_end = std::min(c0 + 4, n);
        for (std::size_t c = c0 + 1; c < c_end; ++c) {
          if (heap[c].f < heap[best].f) {
            best = c;
          }
        }
        if (last.f <= heap[best].f) {
          break;
        }
        heap[pos] = heap[best];
        pos = best;
      }
      heap[pos] = last;
    }
    return top;
  }
};

thread_local PlannerWorkspace g_ws;

inline bool InBounds(const CostGridView& g, int mx, int my) {
  return static_cast<unsigned>(mx) < static_cast<unsigned>(g.width) &&
         static_cast<unsigned>(my) < static_cast<unsigned>(g.height);
}

inline uint8_t CellCost(const CostGridView& g, int mx, int my) {
  return g.data[static_cast<std::size_t>(my) * static_cast<std::size_t>(g.width) +
                static_cast<std::size_t>(mx)];
}

inline bool IsTraversable(uint8_t c, uint8_t limit, bool allow_unknown) {
  return (c == kUnknownCost) ? allow_unknown : (c < limit);
}

inline bool IsPassable(const CostGridView& g, int mx, int my, uint8_t limit, bool allow_unk) {
  return InBounds(g, mx, my) && IsTraversable(CellCost(g, mx, my), limit, allow_unk);
}

inline bool WorldToMap(const CostGridView& g, double wx, double wy, int& mx, int& my) {
  if (!std::isfinite(g.resolution) || g.resolution <= 1e-9 ||
      !std::isfinite(g.origin_x) || !std::isfinite(g.origin_y) ||
      !std::isfinite(wx) || !std::isfinite(wy)) {
    return false;
  }
  const double inv_res = 1.0 / g.resolution;
  const double fx = std::floor((wx - g.origin_x) * inv_res);
  const double fy = std::floor((wy - g.origin_y) * inv_res);
  if (fx < 0.0 || fy < 0.0 ||
      fx >= static_cast<double>(g.width) || fy >= static_cast<double>(g.height)) {
    return false;
  }
  mx = static_cast<int>(fx);
  my = static_cast<int>(fy);
  return InBounds(g, mx, my);
}

inline Point2D MapToWorld(const CostGridView& g, int mx, int my) {
  return {g.origin_x + (static_cast<double>(mx) + 0.5) * g.resolution,
          g.origin_y + (static_cast<double>(my) + 0.5) * g.resolution};
}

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
inline int32_t JumpCardinal(const CostGridView& g, int x, int y, int dx, int dy,
                            int gx, int gy, uint8_t obs, bool allow_unk,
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
    bool prev_up_obs = has_up && !IsTraversable(row_up[x], obs, allow_unk);
    bool prev_dn_obs = has_dn && !IsTraversable(row_dn[x], obs, allow_unk);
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
      const bool cur_up_pass = has_up && IsTraversable(row_up[x], obs, allow_unk);
      const bool cur_dn_pass = has_dn && IsTraversable(row_dn[x], obs, allow_unk);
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
      bool prev_rt_obs = !IsTraversable(data[idx + 1], obs, allow_unk);
      bool prev_lt_obs = !IsTraversable(data[idx - 1], obs, allow_unk);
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
        const bool cur_rt_pass = IsTraversable(data[idx + 1], obs, allow_unk);
        const bool cur_lt_pass = IsTraversable(data[idx - 1], obs, allow_unk);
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
    bool prev_rt_obs = has_rt && !IsTraversable(data[idx + 1], obs, allow_unk);
    bool prev_lt_obs = has_lt && !IsTraversable(data[idx - 1], obs, allow_unk);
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
      const bool cur_rt_pass = has_rt && IsTraversable(data[idx + 1], obs, allow_unk);
      const bool cur_lt_pass = has_lt && IsTraversable(data[idx - 1], obs, allow_unk);
      if ((prev_rt_obs && cur_rt_pass) || (prev_lt_obs && cur_lt_pass)) {
        pen_out = pen;
        return static_cast<int32_t>(idx);
      }
      prev_rt_obs = has_rt && !cur_rt_pass;
      prev_lt_obs = has_lt && !cur_lt_pass;
    }
  }
}

// Lightweight boolean cardinal probe for diagonal JPS (zero float penalty math).
inline bool ProbeCardinal(const CostGridView& g, int x, int y, int dx, int dy,
                          int gx, int gy, uint8_t obs, bool allow_unk) {
  const int w = g.width;
  const int h = g.height;
  const uint8_t* data = g.data;
  if (dx != 0) {
    const bool has_up = (y + 1 < h);
    const bool has_dn = (y > 0);
    const uint8_t* row = data + static_cast<std::ptrdiff_t>(y) * w;
    const uint8_t* row_up = has_up ? (row + w) : nullptr;
    const uint8_t* row_dn = has_dn ? (row - w) : nullptr;
    const bool goal_on_row = (y == gy);
    bool prev_up_obs = has_up && !IsTraversable(row_up[x], obs, allow_unk);
    bool prev_dn_obs = has_dn && !IsTraversable(row_dn[x], obs, allow_unk);
    while (true) {
      if (!prev_up_obs && !prev_dn_obs) {
        // 64-bit SWAR obstacle detector: skips inflated cells (1..252) at 8 cells/iter instead of breaking on any non-zero cost.
        auto has_blocked_swar = [obs, allow_unk](uint64_t word) noexcept -> uint64_t {
          if (obs == 253) {
            constexpr uint64_t kHigh = 0x8080808080808080ULL;
            constexpr uint64_t kLow = 0x0101010101010101ULL;
            const uint64_t ge253 = ((word & ~kHigh) + (3ULL * kLow)) & word & kHigh;
            if (!allow_unk) return ge253;
            const uint64_t inv = ~word;
            // Per-byte zero test on inv without cross-byte borrow propagation.
            const uint64_t is_ff =
                ~(((inv & ~kHigh) + 0x7F7F7F7F7F7F7F7FULL) | inv) & kHigh;
            return ge253 & ~is_ff;
          }
          return word;
        };
        if (dx > 0) {
          while (x + 8 < w && (!goal_on_row || gx <= x || gx > x + 8)) {
            uint64_t m = 0, mu = 0, md = 0;
            std::memcpy(&m, row + x + 1, 8);
            if (has_up) std::memcpy(&mu, row_up + x + 1, 8);
            if (has_dn) std::memcpy(&md, row_dn + x + 1, 8);
            if ((has_blocked_swar(m) | has_blocked_swar(mu) | has_blocked_swar(md)) != 0) break;
            x += 8;
          }
        } else {
          while (x >= 8 && (!goal_on_row || gx >= x || gx < x - 8)) {
            uint64_t m = 0, mu = 0, md = 0;
            std::memcpy(&m, row + x - 8, 8);
            if (has_up) std::memcpy(&mu, row_up + x - 8, 8);
            if (has_dn) std::memcpy(&md, row_dn + x - 8, 8);
            if ((has_blocked_swar(m) | has_blocked_swar(mu) | has_blocked_swar(md)) != 0) break;
            x -= 8;
          }
        }
      }
      x += dx;
      if (static_cast<unsigned>(x) >= static_cast<unsigned>(w)) return false;
      if (!IsTraversable(row[x], obs, allow_unk)) return false;
      if (goal_on_row && x == gx) return true;
      const bool cur_up_pass = has_up && IsTraversable(row_up[x], obs, allow_unk);
      const bool cur_dn_pass = has_dn && IsTraversable(row_dn[x], obs, allow_unk);
      if ((prev_up_obs && cur_up_pass) || (prev_dn_obs && cur_dn_pass)) return true;
      prev_up_obs = has_up && !cur_up_pass;
      prev_dn_obs = has_dn && !cur_dn_pass;
    }
  } else {
    const std::ptrdiff_t stride = static_cast<std::ptrdiff_t>(dy) * w;
    std::ptrdiff_t idx = static_cast<std::ptrdiff_t>(y) * w + x;
    const bool goal_on_col = (x == gx);
    if (x > 0 && x + 1 < w) {
      bool prev_rt_obs = !IsTraversable(data[idx + 1], obs, allow_unk);
      bool prev_lt_obs = !IsTraversable(data[idx - 1], obs, allow_unk);
      const std::ptrdiff_t stride2 = stride * 2;
      const std::ptrdiff_t stride3 = stride * 3;
      const std::ptrdiff_t stride4 = stride * 4;
      while (true) {
        if (!prev_rt_obs && !prev_lt_obs) {
          if (dy > 0) {
            while (y + 4 < h && (!goal_on_col || gy <= y || gy > y + 4)) {
              const uint8_t m =
                  data[idx + stride] | data[idx + stride - 1] | data[idx + stride + 1] |
                  data[idx + stride2] | data[idx + stride2 - 1] | data[idx + stride2 + 1] |
                  data[idx + stride3] | data[idx + stride3 - 1] | data[idx + stride3 + 1] |
                  data[idx + stride4] | data[idx + stride4 - 1] | data[idx + stride4 + 1];
              if (m != 0) break;
              y += 4;
              idx += stride4;
            }
          } else {
            while (y >= 4 && (!goal_on_col || gy >= y || gy < y - 4)) {
              const uint8_t m =
                  data[idx + stride] | data[idx + stride - 1] | data[idx + stride + 1] |
                  data[idx + stride2] | data[idx + stride2 - 1] | data[idx + stride2 + 1] |
                  data[idx + stride3] | data[idx + stride3 - 1] | data[idx + stride3 + 1] |
                  data[idx + stride4] | data[idx + stride4 - 1] | data[idx + stride4 + 1];
              if (m != 0) break;
              y -= 4;
              idx += stride4;
            }
          }
        }
        y += dy;
        if (static_cast<unsigned>(y) >= static_cast<unsigned>(h)) return false;
        idx += stride;
        const uint8_t c = data[idx];
        if (!IsTraversable(c, obs, allow_unk)) return false;
        if (goal_on_col && y == gy) return true;
        const bool cur_rt_pass = IsTraversable(data[idx + 1], obs, allow_unk);
        const bool cur_lt_pass = IsTraversable(data[idx - 1], obs, allow_unk);
        if ((prev_rt_obs && cur_rt_pass) || (prev_lt_obs && cur_lt_pass)) return true;
        prev_rt_obs = !cur_rt_pass;
        prev_lt_obs = !cur_lt_pass;
      }
    }
    const bool has_rt = (x + 1 < w);
    const bool has_lt = (x > 0);
    bool prev_rt_obs = has_rt && !IsTraversable(data[idx + 1], obs, allow_unk);
    bool prev_lt_obs = has_lt && !IsTraversable(data[idx - 1], obs, allow_unk);
    while (true) {
      y += dy;
      if (static_cast<unsigned>(y) >= static_cast<unsigned>(h)) return false;
      idx += stride;
      if (!IsTraversable(data[idx], obs, allow_unk)) return false;
      if (goal_on_col && y == gy) return true;
      const bool cur_rt_pass = has_rt && IsTraversable(data[idx + 1], obs, allow_unk);
      const bool cur_lt_pass = has_lt && IsTraversable(data[idx - 1], obs, allow_unk);
      if ((prev_rt_obs && cur_rt_pass) || (prev_lt_obs && cur_lt_pass)) return true;
      prev_rt_obs = has_rt && !cur_rt_pass;
      prev_lt_obs = has_lt && !cur_lt_pass;
    }
  }
}

// Cost-accumulating diagonal JPS jump with corner-cut prevention.
int32_t JumpDiagonal(const CostGridView& g, int x, int y, int dx, int dy,
                     int gx, int gy, uint8_t obs, bool allow_unk,
                     float cost_scale, float& pen_out) {
  const int w = g.width;
  const int h = g.height;
  const uint8_t* data = g.data;
  float pen = 0.0f;
  while (true) {
    if (!IsPassable(g, x + dx, y, obs, allow_unk) ||
        !IsPassable(g, x, y + dy, obs, allow_unk)) {
      return -1;
    }
    x += dx;
    y += dy;
    if (static_cast<unsigned>(x) >= static_cast<unsigned>(w) ||
        static_cast<unsigned>(y) >= static_cast<unsigned>(h)) {
      return -1;
    }
    const int32_t idx = y * w + x;
    const uint8_t c = data[idx];
    if (!IsTraversable(c, obs, allow_unk)) {
      return -1;
    }
    if (c != 0) {
      pen += (c == kUnknownCost) ? 0.05f : (cost_scale * static_cast<float>(c));
    }
    if (x == gx && y == gy) {
      pen_out = pen;
      return idx;
    }
    if (ProbeCardinal(g, x, y, dx, 0, gx, gy, obs, allow_unk) ||
        ProbeCardinal(g, x, y, 0, dy, gx, gy, obs, allow_unk)) {
      pen_out = pen;
      return idx;
    }
  }
}

inline int32_t JumpDir(const CostGridView& g, int x, int y, int dx, int dy,
                       int gx, int gy, uint8_t obs, bool allow_unk,
                       float cost_scale, float& pen_out) {
  return (dx != 0 && dy != 0)
             ? JumpDiagonal(g, x, y, dx, dy, gx, gy, obs, allow_unk, cost_scale, pen_out)
             : JumpCardinal(g, x, y, dx, dy, gx, gy, obs, allow_unk, cost_scale, pen_out);
}

// Evaluate symmetric G2-continuous quintic Bezier curve (zero curvature at u=0 and u=1).
inline void EvalQuinticBezier(const std::array<Point2D, 6>& q, double u,
                              Point2D& pos, Point2D& deriv) {
  const double v = 1.0 - u;
  const double u2 = u * u;
  const double u3 = u2 * u;
  const double u4 = u3 * u;
  const double u5 = u4 * u;
  const double v2 = v * v;
  const double v3 = v2 * v;
  const double v4 = v3 * v;
  const double v5 = v4 * v;

  const double b0 = v5;
  const double b1 = 5.0 * u * v4;
  const double b2 = 10.0 * u2 * v3;
  const double b3 = 10.0 * u3 * v2;
  const double b4 = 5.0 * u4 * v;
  const double b5 = u5;
  pos.x = b0 * q[0].x + b1 * q[1].x + b2 * q[2].x + b3 * q[3].x + b4 * q[4].x + b5 * q[5].x;
  pos.y = b0 * q[0].y + b1 * q[1].y + b2 * q[2].y + b3 * q[3].y + b4 * q[4].y + b5 * q[5].y;

  const double d0 = 5.0 * v4;
  const double d1 = 20.0 * u * v3;
  const double d2 = 30.0 * u2 * v2;
  const double d3 = 20.0 * u3 * v;
  const double d4 = 5.0 * u4;
  deriv.x = d0 * (q[1].x - q[0].x) + d1 * (q[2].x - q[1].x) + d2 * (q[3].x - q[2].x) +
            d3 * (q[4].x - q[3].x) + d4 * (q[5].x - q[4].x);
  deriv.y = d0 * (q[1].y - q[0].y) + d1 * (q[2].y - q[1].y) + d2 * (q[3].y - q[2].y) +
            d3 * (q[4].y - q[3].y) + d4 * (q[5].y - q[4].y);
}

inline std::array<Point2D, 6> MakeQuinticFillet(const Point2D& corner,
                                                double u1x, double u1y,
                                                double u2x, double u2y,
                                                double d) {
  // Collinear triple endpoints guarantee kappa(0) = kappa(1) = 0 (G2 continuity).
  constexpr double kAlpha = 0.33;
  constexpr double kBeta = 0.67;
  const Point2D a{corner.x - d * u1x, corner.y - d * u1y};
  const Point2D b{corner.x + d * u2x, corner.y + d * u2y};
  return {
      a,
      {a.x + kAlpha * d * u1x, a.y + kAlpha * d * u1y},
      {a.x + kBeta * d * u1x, a.y + kBeta * d * u1y},
      {b.x - kBeta * d * u2x, b.y - kBeta * d * u2y},
      {b.x - kAlpha * d * u2x, b.y - kAlpha * d * u2y},
      b,
  };
}

bool FilletIsCollisionFree(const CostGridView& g, const std::array<Point2D, 6>& q,
                           uint8_t allowed_cost, bool allow_unknown) {
  double approx_len = 0.0;
  for (int k = 0; k < 5; ++k) {
    approx_len += std::hypot(q[k + 1].x - q[k].x, q[k + 1].y - q[k].y);
  }
  const double step_m = std::max(0.005, 0.5 * g.resolution);
  const int checks = std::clamp(static_cast<int>(std::ceil(approx_len / step_m)), 11, 128);
  int prev_mx = 0, prev_my = 0;
  bool have_prev = WorldToMap(g, q[0].x, q[0].y, prev_mx, prev_my);
  for (int k = 1; k < checks; ++k) {
    const double u = static_cast<double>(k) / static_cast<double>(checks);
    Point2D p, d;
    EvalQuinticBezier(q, u, p, d);
    int mx = 0, my = 0;
    if (!WorldToMap(g, p.x, p.y, mx, my) ||
        !IsTraversable(CellCost(g, mx, my), allowed_cost, allow_unknown)) {
      return false;
    }
    if (have_prev && (std::abs(mx - prev_mx) > 1 || std::abs(my - prev_my) > 1)) {
      if (!LineOfSightClear(g, prev_mx, prev_my, mx, my, allowed_cost, allow_unknown)) {
        return false;
      }
    }
    prev_mx = mx;
    prev_my = my;
    have_prev = true;
  }
  return true;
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

}  // namespace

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

  const int w = grid.width;
  const std::size_t total_cells =
      static_cast<std::size_t>(w) * static_cast<std::size_t>(grid.height);
  const int32_t start_idx = sy * w + sx;
  const int32_t goal_idx = gy * w + gx;

  std::vector<std::pair<int, int>> grid_path;
  if (LineOfSightClear(grid, sx, sy, gx, gy, cfg.safety_cost, cfg.allow_unknown)) {
    grid_path.emplace_back(sx, sy);
    if (sx != gx || sy != gy) {
      grid_path.emplace_back(gx, gy);
    }
  } else {
    g_ws.Prepare(total_cells);
    const uint32_t stamp = g_ws.stamp;
    float* g_score = g_ws.g_score.data();
    int32_t* parent = g_ws.parent.data();
    uint32_t* visited = g_ws.visited_stamp.data();
    uint32_t* closed = g_ws.closed_stamp.data();
    const float cost_scale =
        std::max(0.0f, static_cast<float>(cfg.cost_weight)) * (1.0f / 252.0f);

    const auto heuristic = [&](int x, int y) -> float {
      const float dx = static_cast<float>(std::abs(x - gx));
      const float dy = static_cast<float>(std::abs(y - gy));
      const float dmin = (dx < dy) ? dx : dy;
      const float dmax = (dx < dy) ? dy : dx;
      return (dmax + kDiagDiffF * dmin) * 1.0001f;
    };

    const auto relax = [&](int32_t cur_idx, int32_t nidx, int nx, int ny, float ng) {
      if (closed[nidx] == stamp) {
        return;
      }
      if (visited[nidx] != stamp || ng < g_score[nidx]) {
        visited[nidx] = stamp;
        g_score[nidx] = ng;
        parent[nidx] = cur_idx;
        g_ws.Push(ng + heuristic(nx, ny), nidx);
      }
    };

    visited[start_idx] = stamp;
    g_score[start_idx] = 0.0f;
    parent[start_idx] = -1;
    g_ws.Push(heuristic(sx, sy), start_idx);

    static constexpr std::array<int, 8> kDx = {1, -1, 0, 0, 1, 1, -1, -1};
    static constexpr std::array<int, 8> kDy = {0, 0, 1, -1, 1, -1, 1, -1};

    int expansions = 0;
    bool found = false;
    while (!g_ws.heap.empty()) {
      if (cancel_checker && (expansions & 1023) == 0 && cancel_checker()) {
        return result;
      }
      const HeapNode cur = g_ws.Pop();
      if (closed[cur.idx] == stamp) {
        continue;
      }
      closed[cur.idx] = stamp;
      if (cur.idx == goal_idx) {
        found = true;
        break;
      }
      if (++expansions > cfg.max_expansions) {
        break;
      }

      const int cx = cur.idx % w;
      const int cy = cur.idx / w;
      const float cur_g = g_score[cur.idx];

      std::array<std::pair<int, int>, 8> dirs;
      int ndirs = 0;
      const int32_t pidx = parent[cur.idx];
      if (pidx < 0) {
        for (int d = 0; d < 8; ++d) {
          dirs[ndirs++] = {kDx[d], kDy[d]};
        }
      } else {
        const int px = pidx % w;
        const int py = pidx / w;
        const int dx = (cx > px) ? 1 : ((cx < px) ? -1 : 0);
        const int dy = (cy > py) ? 1 : ((cy < py) ? -1 : 0);
        if (dx != 0 && dy != 0) {
          dirs[ndirs++] = {dx, 0};
          dirs[ndirs++] = {0, dy};
          dirs[ndirs++] = {dx, dy};
        } else if (dx != 0) {
          dirs[ndirs++] = {dx, 0};
          if (!IsPassable(grid, cx - dx, cy + 1, cfg.obstacle_cost, cfg.allow_unknown) &&
              IsPassable(grid, cx, cy + 1, cfg.obstacle_cost, cfg.allow_unknown)) {
            dirs[ndirs++] = {0, 1};
            if (IsPassable(grid, cx + dx, cy, cfg.obstacle_cost, cfg.allow_unknown)) {
              dirs[ndirs++] = {dx, 1};
            }
          }
          if (!IsPassable(grid, cx - dx, cy - 1, cfg.obstacle_cost, cfg.allow_unknown) &&
              IsPassable(grid, cx, cy - 1, cfg.obstacle_cost, cfg.allow_unknown)) {
            dirs[ndirs++] = {0, -1};
            if (IsPassable(grid, cx + dx, cy, cfg.obstacle_cost, cfg.allow_unknown)) {
              dirs[ndirs++] = {dx, -1};
            }
          }
        } else {
          dirs[ndirs++] = {0, dy};
          if (!IsPassable(grid, cx + 1, cy - dy, cfg.obstacle_cost, cfg.allow_unknown) &&
              IsPassable(grid, cx + 1, cy, cfg.obstacle_cost, cfg.allow_unknown)) {
            dirs[ndirs++] = {1, 0};
            if (IsPassable(grid, cx, cy + dy, cfg.obstacle_cost, cfg.allow_unknown)) {
              dirs[ndirs++] = {1, dy};
            }
          }
          if (!IsPassable(grid, cx - 1, cy - dy, cfg.obstacle_cost, cfg.allow_unknown) &&
              IsPassable(grid, cx - 1, cy, cfg.obstacle_cost, cfg.allow_unknown)) {
            dirs[ndirs++] = {-1, 0};
            if (IsPassable(grid, cx, cy + dy, cfg.obstacle_cost, cfg.allow_unknown)) {
              dirs[ndirs++] = {-1, dy};
            }
          }
        }
      }

      for (int i = 0; i < ndirs; ++i) {
        const int ddx = dirs[i].first;
        const int ddy = dirs[i].second;
        float pen_sum = 0.0f;
        const int32_t jidx = JumpDir(grid, cx, cy, ddx, ddy, gx, gy,
                                     cfg.obstacle_cost, cfg.allow_unknown,
                                     cost_scale, pen_sum);
        if (jidx < 0) {
          continue;
        }
        const int jx = jidx % w;
        const int jy = jidx / w;
        const int steps = std::max(std::abs(jx - cx), std::abs(jy - cy));
        const float unit = (ddx != 0 && ddy != 0) ? kSqrt2F : 1.0f;
        relax(cur.idx, jidx, jx, jy, cur_g + unit * (static_cast<float>(steps) + pen_sum));
      }
    }

    result.expanded_nodes = expansions;
    if (!found) {
      return result;
    }

    std::size_t walk_steps = 0;
    int32_t cur = goal_idx;
    for (; cur != -1 && walk_steps < total_cells; cur = parent[cur], ++walk_steps) {
      grid_path.emplace_back(cur % w, cur / w);
      if (cur == start_idx) {
        break;
      }
    }
    if (cur != start_idx) {
      return result;
    }
    std::reverse(grid_path.begin(), grid_path.end());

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

  // Analytical G2 quintic Bezier corner filleting (O(corners), zero Laplacian iterations).
  const double spacing = std::max(0.005, cfg.sample_spacing_m);
  struct CornerFillet {
    bool active{false};
    std::array<Point2D, 6> q{};
  };
  const std::size_t m = poly.size();
  std::vector<CornerFillet> fillets(m);

  if (m >= 3 && cfg.smooth_iterations > 0) {
    // Allow larger setback when min_turning_radius_m is configured so G2 fillets stay within
    // kinematic curvature limits (kappa_max <= 1 / R_min) wherever corridor width permits.
    const double max_fillet_setback_m =
        std::clamp(std::max(0.60, 2.2 * cfg.min_turning_radius_m), 0.60, 1.60);
    for (std::size_t i = 1; i + 1 < m; ++i) {
      const double ax = poly[i].x - poly[i - 1].x;
      const double ay = poly[i].y - poly[i - 1].y;
      const double bx = poly[i + 1].x - poly[i].x;
      const double by = poly[i + 1].y - poly[i].y;
      const double la = std::sqrt(ax * ax + ay * ay);
      const double lb = std::sqrt(bx * bx + by * by);
      if (la < 0.06 || lb < 0.06) {
        continue;
      }
      const double u1x = ax / la, u1y = ay / la;
      const double u2x = bx / lb, u2y = by / lb;
      const double dot = std::clamp(u1x * u2x + u1y * u2y, -1.0, 1.0);
      if (dot > 0.998) {
        continue;
      }

      const double d_max = std::min({0.48 * la, 0.48 * lb, max_fillet_setback_m});
      auto find_best_fillet = [&](uint8_t cost_limit, std::array<Point2D, 6>& out_q) -> double {
        auto q_hi = MakeQuinticFillet(poly[i], u1x, u1y, u2x, u2y, d_max);
        if (FilletIsCollisionFree(grid, q_hi, cost_limit, cfg.allow_unknown)) {
          out_q = q_hi;
          return d_max;
        }
        double lo = 0.0;
        double hi = d_max;
        double best_d = 0.0;
        for (int it = 0; it < 6; ++it) {
          const double mid = 0.5 * (lo + hi);
          if (mid < 0.04) {
            break;
          }
          auto q_mid = MakeQuinticFillet(poly[i], u1x, u1y, u2x, u2y, mid);
          if (FilletIsCollisionFree(grid, q_mid, cost_limit, cfg.allow_unknown)) {
            best_d = mid;
            out_q = q_mid;
            lo = mid;
          } else {
            hi = mid;
          }
        }
        return best_d;
      };

      std::array<Point2D, 6> best_q{};
      // Prefer fillets that stay within safety_cost clearance; fall back to obstacle_cost in tight gaps.
      double best_d = find_best_fillet(cfg.safety_cost, best_q);
      if (best_d < std::min(0.25, 0.5 * d_max)) {
        std::array<Point2D, 6> fallback_q{};
        const double fallback_d = find_best_fillet(cfg.obstacle_cost, fallback_q);
        if (fallback_d > best_d) {
          best_d = fallback_d;
          best_q = fallback_q;
        }
      }
      if (best_d >= 0.04) {
        // Verify peak fillet curvature (at u=0.5) stays within kinematic turning radius;
        // if a tight corner cannot fit a feasible fillet, leave it as a crisp vertex so
        // ExactPathTracker brakes and pivots cleanly instead of understeering into walls.
        bool curvature_ok = true;
        if (cfg.min_turning_radius_m > 1e-3) {
          Point2D p_l, d_l, p_m, d_m, p_r, d_r;
          EvalQuinticBezier(best_q, 0.45, p_l, d_l);
          EvalQuinticBezier(best_q, 0.50, p_m, d_m);
          EvalQuinticBezier(best_q, 0.55, p_r, d_r);
          const double ax = p_m.x - p_l.x;
          const double ay = p_m.y - p_l.y;
          const double bx = p_r.x - p_m.x;
          const double by = p_r.y - p_m.y;
          const double la = std::hypot(ax, ay);
          const double lb = std::hypot(bx, by);
          const double lc = std::hypot(ax + bx, ay + by);
          const double denom = la * lb * lc;
          if (denom > 1e-9) {
            const double peak_kappa = std::abs(2.0 * (ax * by - ay * bx)) / denom;
            if (peak_kappa > 1.15 / cfg.min_turning_radius_m) {
              curvature_ok = false;
            }
          }
        }
        if (curvature_ok) {
          fillets[i].active = true;
          fillets[i].q = best_q;
        }
      }
    }
  }

  // Emit uniformly sampled poses with exact analytical tangent headings (skip micro-chords).
  const double min_step2 = (0.25 * spacing) * (0.25 * spacing);
  auto append_pose = [&](double x, double y, double yaw, bool force = false) {
    if (!result.poses.empty()) {
      const double dx = x - result.poses.back().x;
      const double dy = y - result.poses.back().y;
      const double d2 = dx * dx + dy * dy;
      if (!force && d2 < min_step2) {
        return;
      }
      if (d2 < 1e-12) {
        return;
      }
      result.path_length_m += std::sqrt(d2);
    }
    result.poses.push_back({x, y, yaw});
  };

  auto emit_line = [&](const Point2D& a, const Point2D& b, bool force_end) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len = std::sqrt(dx * dx + dy * dy);
    if (len < 1e-6) {
      return;
    }
    const double yaw = std::atan2(dy, dx);
    const int segs = std::max(1, static_cast<int>(std::ceil(len / spacing)));
    const double inv_s = 1.0 / static_cast<double>(segs);
    for (int k = 0; k <= segs; ++k) {
      const double t = static_cast<double>(k) * inv_s;
      append_pose(a.x + t * dx, a.y + t * dy, yaw, force_end && k == segs);
    }
  };

  if (m == 1) {
    result.poses.push_back({poly[0].x, poly[0].y, 0.0});
  } else {
    for (std::size_t i = 0; i + 1 < m; ++i) {
      const Point2D seg_start = fillets[i].active ? fillets[i].q[5] : poly[i];
      const Point2D seg_end = fillets[i + 1].active ? fillets[i + 1].q[0] : poly[i + 1];
      const bool is_last_seg = (i + 2 == m) && !fillets[i + 1].active;
      emit_line(seg_start, seg_end, is_last_seg);

      if (fillets[i + 1].active) {
        const auto& q = fillets[i + 1].q;
        double approx_len = 0.0;
        for (int k = 0; k < 5; ++k) {
          const double ddx = q[k + 1].x - q[k].x;
          const double ddy = q[k + 1].y - q[k].y;
          approx_len += std::sqrt(ddx * ddx + ddy * ddy);
        }
        const int segs = std::max(8, static_cast<int>(std::ceil(approx_len / spacing)));
        const double inv_s = 1.0 / static_cast<double>(segs);
        for (int k = 1; k <= segs; ++k) {
          const double u = static_cast<double>(k) * inv_s;
          Point2D p, d;
          EvalQuinticBezier(q, u, p, d);
          append_pose(p.x, p.y, std::atan2(d.y, d.x), false);
        }
      }
    }
  }

  if (result.poses.empty() && !poly.empty()) {
    result.poses.push_back({poly.back().x, poly.back().y, 0.0});
  }

  result.max_curvature_inv_m = ComputeMaxCurvature(result.poses);
  result.success = !result.poses.empty();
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
