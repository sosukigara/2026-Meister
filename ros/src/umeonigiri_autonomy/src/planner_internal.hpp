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


bool SnapToFreeCell(const CostGridView& g, int& mx, int& my, int radius_cells,
                    uint8_t obstacle_cost, bool allow_unknown);
bool LineOfSightClear(const CostGridView& g, int x0, int y0, int x1, int y1,
                      uint8_t max_cost, bool allow_unknown);
int32_t JumpCardinal(const CostGridView& g, int x, int y, int dx, int dy, int gx, int gy,
                     uint8_t obs, bool allow_unk, float cost_scale, float& pen_out);
bool ProbeCardinal(const CostGridView& g, int x, int y, int dx, int dy, int gx, int gy,
                   uint8_t obs, bool allow_unk);
int32_t JumpDiagonal(const CostGridView& g, int x, int y, int dx, int dy, int gx, int gy,
                     uint8_t obs, bool allow_unk, float cost_scale, float& pen_out);
int32_t JumpDir(const CostGridView& g, int x, int y, int dx, int dy, int gx, int gy,
                uint8_t obs, bool allow_unk, float cost_scale, float& pen_out);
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
                           uint8_t allowed_cost, bool allow_unknown);
void BuildSmoothedPoses(const CostGridView& grid, const std::vector<Point2D>& poly,
                        const PlannerConfig& cfg, PlanResult& result);

}  // namespace planner_detail
}  // namespace umeonigiri_autonomy
