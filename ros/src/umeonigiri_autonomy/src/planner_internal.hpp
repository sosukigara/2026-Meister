// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <utility>
#include <vector>

#include "umeonigiri_autonomy/shortest_smooth_planner_core.hpp"

namespace umeonigiri_autonomy {
namespace planner_detail {

constexpr uint8_t kLethalCost = 254;
constexpr uint8_t kUnknownCost = 255;
constexpr float kSqrt2F = 1.4142135623730950488f;
constexpr float kDiagDiffF = kSqrt2F - 1.0f;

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

inline thread_local PlannerWorkspace g_ws;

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

// Pre-sample robot footprint vertices and edge points at grid resolution.
// Vertices are stored first so lethal obstacle contacts fail fast.
inline std::vector<Point2D> BuildFootprintPerimeter(
    const std::vector<Point2D>& footprint, double resolution) {
  std::vector<Point2D> out;
  if (footprint.empty() || !std::isfinite(resolution) || resolution <= 1e-9) {
    return out;
  }
  out.reserve(footprint.size() * 16);
  for (const auto& pt : footprint) {
    if (std::isfinite(pt.x) && std::isfinite(pt.y)) {
      out.push_back(pt);
    }
  }
  const std::size_t n = out.size();
  if (n < 2) {
    return out;
  }
  const std::size_t edges = (n == 2) ? 1 : n;
  for (std::size_t i = 0; i < edges; ++i) {
    const Point2D a = out[i];
    const Point2D b = out[(i + 1) % n];
    const double len = std::hypot(b.x - a.x, b.y - a.y);
    if (!std::isfinite(len) || len <= 1e-9) {
      continue;
    }
    const int steps = static_cast<int>(std::clamp(std::ceil(len / resolution), 1.0, 4096.0));
    for (int k = 1; k < steps; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(steps);
      out.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
    }
  }
  return out;
}

// Verify no point on the oriented robot footprint touches a LETHAL_OBSTACLE (254) cell,
// matching Nav2 IsPathValid's FootprintCollisionChecker to prevent replan loops.
inline bool FootprintPoseClear(const CostGridView& g, double x, double y,
                               double cos_y, double sin_y,
                               const std::vector<Point2D>& perimeter,
                               bool allow_unknown) {
  if (perimeter.empty()) {
    return true;
  }
  if (!g.data || !std::isfinite(g.resolution) || g.resolution <= 1e-9 ||
      !std::isfinite(g.origin_x) || !std::isfinite(g.origin_y) ||
      !std::isfinite(x) || !std::isfinite(y) ||
      !std::isfinite(cos_y) || !std::isfinite(sin_y)) {
    return false;
  }
  const double inv_res = 1.0 / g.resolution;
  const double ox = g.origin_x;
  const double oy = g.origin_y;
  const double dw = static_cast<double>(g.width);
  const double dh = static_cast<double>(g.height);
  for (const auto& pt : perimeter) {
    const double wx = x + pt.x * cos_y - pt.y * sin_y;
    const double wy = y + pt.x * sin_y + pt.y * cos_y;
    const double fx = std::floor((wx - ox) * inv_res);
    const double fy = std::floor((wy - oy) * inv_res);
    // Use positive range predicate so NaN coordinates always fail closed instead of causing UB.
    if (!(fx >= 0.0 && fy >= 0.0 && fx < dw && fy < dh)) {
      return false;
    }
    const int mx = static_cast<int>(fx);
    const int my = static_cast<int>(fy);
    if (!InBounds(g, mx, my)) {
      return false;
    }
    const uint8_t fc = CellCost(g, mx, my);
    if (fc == kLethalCost || (!allow_unknown && fc == kUnknownCost)) {
      return false;
    }
  }
  return true;
}


bool SnapToFreeCell(const CostGridView& g, int& mx, int& my, int radius_cells,
                    uint8_t obstacle_cost, bool allow_unknown);
bool LineOfSightClear(const CostGridView& g, int x0, int y0, int x1, int y1,
                      uint8_t max_cost, bool allow_unknown);

inline bool CheckPoseRangeClear(const CostGridView& grid,
                                const std::vector<Pose2D>& poses,
                                std::size_t begin_idx,
                                const PlannerConfig& cfg,
                                const std::vector<Point2D>& perimeter,
                                double* length_out,
                                std::size_t* first_blocked_out) {
  double total_len = 0.0;
  int prev_mx = 0, prev_my = 0;
  double last_fp_x = 0.0, last_fp_y = 0.0, last_fp_yaw = 0.0;
  bool have_fp = false;
  const double fp_step_sq = (0.5 * grid.resolution) * (0.5 * grid.resolution);
  for (std::size_t i = begin_idx; i < poses.size(); ++i) {
    int mx = 0, my = 0;
    if (!std::isfinite(poses[i].yaw) ||
        !WorldToMap(grid, poses[i].x, poses[i].y, mx, my) ||
        !IsTraversable(CellCost(grid, mx, my), cfg.obstacle_cost, cfg.allow_unknown)) {
      if (first_blocked_out) *first_blocked_out = i;
      return false;
    }
    if (!perimeter.empty()) {
      const double fdx = poses[i].x - last_fp_x;
      const double fdy = poses[i].y - last_fp_y;
      const double dyaw = std::abs(std::remainder(poses[i].yaw - last_fp_yaw, 6.2831853071795864769));
      if (!have_fp || (i + 1 == poses.size()) || (fdx * fdx + fdy * fdy) >= fp_step_sq || dyaw >= 0.03) {
        if (!FootprintPoseClear(grid, poses[i].x, poses[i].y,
                                std::cos(poses[i].yaw), std::sin(poses[i].yaw),
                                perimeter, cfg.allow_unknown)) {
          if (first_blocked_out) *first_blocked_out = i;
          return false;
        }
        last_fp_x = poses[i].x;
        last_fp_y = poses[i].y;
        last_fp_yaw = poses[i].yaw;
        have_fp = true;
      }
    }
    if (i > begin_idx) {
      if ((std::abs(mx - prev_mx) > 1 || std::abs(my - prev_my) > 1) &&
          !LineOfSightClear(grid, prev_mx, prev_my, mx, my, cfg.obstacle_cost, cfg.allow_unknown)) {
        if (first_blocked_out) *first_blocked_out = i;
        return false;
      }
      if (length_out) {
        total_len += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
      }
    }
    prev_mx = mx;
    prev_my = my;
  }
  if (length_out) *length_out = total_len;
  return true;
}
int32_t JumpCardinal(const CostGridView& g, int x, int y, int dx, int dy, int gx, int gy,
                     uint8_t obs, uint8_t branch_cost, bool allow_unk, float cost_scale,
                     float& pen_out);
bool ProbeCardinal(const CostGridView& g, int x, int y, int dx, int dy, int gx, int gy,
                   uint8_t obs, uint8_t branch_cost, bool allow_unk);
int32_t JumpDiagonal(const CostGridView& g, int x, int y, int dx, int dy, int gx, int gy,
                     uint8_t obs, uint8_t branch_cost, bool allow_unk, float cost_scale,
                     float& pen_out);
int32_t JumpDir(const CostGridView& g, int x, int y, int dx, int dy, int gx, int gy,
                uint8_t obs, uint8_t branch_cost, bool allow_unk, float cost_scale,
                float& pen_out);
bool RunJpsSearch(const CostGridView& grid, int sx, int sy, int gx, int gy,
                  const PlannerConfig& cfg, const std::function<bool()>& cancel_checker,
                  std::vector<std::pair<int, int>>& grid_path, int& expanded_nodes);
void StringPullGridPath(const CostGridView& grid, const PlannerConfig& cfg,
                        std::vector<std::pair<int, int>>& grid_path);
std::vector<Point2D> BuildPathPolyline(const CostGridView& grid,
                                       const std::vector<std::pair<int, int>>& grid_path,
                                       const Point2D& start, const Point2D& goal,
                                       const PlannerConfig& cfg);
void CollapseChamferedCorners(const CostGridView& grid, std::vector<Point2D>& poly,
                              uint8_t obstacle_cost, bool allow_unknown);
double ComputeMaxCurvature(const std::vector<Pose2D>& poses);
void EvalQuinticBezier(const std::array<Point2D, 6>& q, double u, Point2D& pos,
                       Point2D& deriv);
std::array<Point2D, 6> MakeQuinticFillet(const Point2D& corner, double u1x, double u1y,
                                         double u2x, double u2y, double d);
bool FilletIsCollisionFree(const CostGridView& g, const std::array<Point2D, 6>& q,
                           uint8_t allowed_cost, bool allow_unknown,
                           const std::vector<Point2D>& footprint_perimeter = {});
void BuildSmoothedPoses(const CostGridView& grid, const std::vector<Point2D>& poly,
                        const PlannerConfig& cfg, PlanResult& result);

}  // namespace planner_detail
}  // namespace umeonigiri_autonomy
