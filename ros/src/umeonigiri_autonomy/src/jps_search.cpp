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

// Lightweight boolean cardinal probe for diagonal JPS (zero float penalty math).
inline bool ProbeCardinal(const CostGridView& g, int x, int y, int dx, int dy,
                          int gx, int gy, uint8_t obs, uint8_t branch_cost, bool allow_unk) {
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
    bool prev_up_obs = has_up && !IsTraversable(row_up[x], branch_cost, allow_unk);
    bool prev_dn_obs = has_dn && !IsTraversable(row_dn[x], branch_cost, allow_unk);
    while (true) {
      if (!prev_up_obs && !prev_dn_obs) {
        // 64-bit SWAR obstacle detector: when branch_cost == obs == 253 skips inflated cells at
        // 8 cells/iter; when cost-aware branching is active (branch_cost < obs), skips zero-cost corridors.
        auto has_blocked_swar = [obs, branch_cost, allow_unk](uint64_t word) noexcept -> uint64_t {
          if (obs == 253 && branch_cost == 253) {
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
      const bool cur_up_pass = has_up && IsTraversable(row_up[x], branch_cost, allow_unk);
      const bool cur_dn_pass = has_dn && IsTraversable(row_dn[x], branch_cost, allow_unk);
      if ((prev_up_obs && cur_up_pass) || (prev_dn_obs && cur_dn_pass)) return true;
      prev_up_obs = has_up && !cur_up_pass;
      prev_dn_obs = has_dn && !cur_dn_pass;
    }
  } else {
    const std::ptrdiff_t stride = static_cast<std::ptrdiff_t>(dy) * w;
    std::ptrdiff_t idx = static_cast<std::ptrdiff_t>(y) * w + x;
    const bool goal_on_col = (x == gx);
    if (x > 0 && x + 1 < w) {
      bool prev_rt_obs = !IsTraversable(data[idx + 1], branch_cost, allow_unk);
      bool prev_lt_obs = !IsTraversable(data[idx - 1], branch_cost, allow_unk);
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
        const bool cur_rt_pass = IsTraversable(data[idx + 1], branch_cost, allow_unk);
        const bool cur_lt_pass = IsTraversable(data[idx - 1], branch_cost, allow_unk);
        if ((prev_rt_obs && cur_rt_pass) || (prev_lt_obs && cur_lt_pass)) return true;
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
      if (static_cast<unsigned>(y) >= static_cast<unsigned>(h)) return false;
      idx += stride;
      if (!IsTraversable(data[idx], obs, allow_unk)) return false;
      if (goal_on_col && y == gy) return true;
      const bool cur_rt_pass = has_rt && IsTraversable(data[idx + 1], branch_cost, allow_unk);
      const bool cur_lt_pass = has_lt && IsTraversable(data[idx - 1], branch_cost, allow_unk);
      if ((prev_rt_obs && cur_rt_pass) || (prev_lt_obs && cur_lt_pass)) return true;
      prev_rt_obs = has_rt && !cur_rt_pass;
      prev_lt_obs = has_lt && !cur_lt_pass;
    }
  }
}

// Cost-accumulating diagonal JPS jump with corner-cut prevention.
int32_t JumpDiagonal(const CostGridView& g, int x, int y, int dx, int dy,
                     int gx, int gy, uint8_t obs, uint8_t branch_cost, bool allow_unk,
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
    if (ProbeCardinal(g, x, y, dx, 0, gx, gy, obs, branch_cost, allow_unk) ||
        ProbeCardinal(g, x, y, 0, dy, gx, gy, obs, branch_cost, allow_unk)) {
      pen_out = pen;
      return idx;
    }
  }
}

inline int32_t JumpDir(const CostGridView& g, int x, int y, int dx, int dy,
                       int gx, int gy, uint8_t obs, uint8_t branch_cost, bool allow_unk,
                       float cost_scale, float& pen_out) {
  return (dx != 0 && dy != 0)
             ? JumpDiagonal(g, x, y, dx, dy, gx, gy, obs, branch_cost, allow_unk, cost_scale, pen_out)
             : JumpCardinal(g, x, y, dx, dy, gx, gy, obs, branch_cost, allow_unk, cost_scale, pen_out);
}

bool RunJpsSearch(const CostGridView& grid, int sx, int sy, int gx, int gy,
                  const PlannerConfig& cfg, const std::function<bool()>& cancel_checker,
                  std::vector<std::pair<int, int>>& grid_path, int& expanded_nodes) {
  const int w = grid.width;
  const std::size_t total_cells =
      static_cast<std::size_t>(w) * static_cast<std::size_t>(grid.height);
  const int32_t start_idx = sy * w + sx;
  const int32_t goal_idx = gy * w + gx;
    g_ws.Prepare(total_cells);
    const uint32_t stamp = g_ws.stamp;
    float* g_score = g_ws.g_score.data();
    int32_t* parent = g_ws.parent.data();
    uint32_t* visited = g_ws.visited_stamp.data();
    uint32_t* closed = g_ws.closed_stamp.data();
    const float cost_scale =
        std::max(0.0f, static_cast<float>(cfg.cost_weight)) * (1.0f / 252.0f);
    // Soft forced-neighbor threshold at safety_cost lets JPS branch around high-cost inflation
    // patches while keeping obstacle_cost passability for narrow corridors.
    const uint8_t branch_cost =
        (cost_scale > 0.0f && cfg.safety_cost < cfg.obstacle_cost)
            ? cfg.safety_cost
            : cfg.obstacle_cost;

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
        return false;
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
          if (!IsPassable(grid, cx - dx, cy + 1, branch_cost, cfg.allow_unknown) &&
              IsPassable(grid, cx, cy + 1, cfg.obstacle_cost, cfg.allow_unknown)) {
            dirs[ndirs++] = {0, 1};
            if (IsPassable(grid, cx + dx, cy, cfg.obstacle_cost, cfg.allow_unknown)) {
              dirs[ndirs++] = {dx, 1};
            }
          }
          if (!IsPassable(grid, cx - dx, cy - 1, branch_cost, cfg.allow_unknown) &&
              IsPassable(grid, cx, cy - 1, cfg.obstacle_cost, cfg.allow_unknown)) {
            dirs[ndirs++] = {0, -1};
            if (IsPassable(grid, cx + dx, cy, cfg.obstacle_cost, cfg.allow_unknown)) {
              dirs[ndirs++] = {dx, -1};
            }
          }
        } else {
          dirs[ndirs++] = {0, dy};
          if (!IsPassable(grid, cx + 1, cy - dy, branch_cost, cfg.allow_unknown) &&
              IsPassable(grid, cx + 1, cy, cfg.obstacle_cost, cfg.allow_unknown)) {
            dirs[ndirs++] = {1, 0};
            if (IsPassable(grid, cx, cy + dy, cfg.obstacle_cost, cfg.allow_unknown)) {
              dirs[ndirs++] = {1, dy};
            }
          }
          if (!IsPassable(grid, cx - 1, cy - dy, branch_cost, cfg.allow_unknown) &&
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
                                     cfg.obstacle_cost, branch_cost, cfg.allow_unknown,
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

    expanded_nodes = expansions;
    if (!found) {
      return false;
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
      return false;
    }
    std::reverse(grid_path.begin(), grid_path.end());
  return true;
}

}  // namespace planner_detail
}  // namespace umeonigiri_autonomy
