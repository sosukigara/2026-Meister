// SPDX-License-Identifier: MIT
#pragma once
// Shared benchmark implementations for bench_autonomy_hotpaths (Phase 0).
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <new>
#include <string>
#include <utility>
#include <vector>

#include "umeonigiri_autonomy/exact_path_tracker_core.hpp"
#include "umeonigiri_autonomy/forward_clearance_checker.hpp"
#include "umeonigiri_autonomy/shortest_smooth_planner_core.hpp"

namespace umeonigiri_autonomy {
namespace bench {

extern std::atomic<std::size_t> g_allocs;
extern thread_local bool g_count_allocs;


using Clock = std::chrono::steady_clock;

double UsSince(Clock::time_point t0) {
  return std::chrono::duration<double, std::micro>(Clock::now() - t0).count();
}

struct Percentiles {
  double p50{0.0}, p95{0.0}, p99{0.0}, mean{0.0};
};

Percentiles Summarize(std::vector<double> v) {
  Percentiles out;
  if (v.empty()) return out;
  double sum = 0.0;
  for (double x : v) sum += x;
  out.mean = sum / static_cast<double>(v.size());
  std::sort(v.begin(), v.end());
  auto at = [&](double q) {
    const double idx = q * static_cast<double>(v.size() - 1);
    return v[static_cast<std::size_t>(std::llround(idx))];
  };
  out.p50 = at(0.50);
  out.p95 = at(0.95);
  out.p99 = at(0.99);
  return out;
}

std::vector<Point2D> MakeCurvyPath() {
  std::vector<Point2D> path;
  for (double x = 0.0; x <= 40.0 + 1e-9; x += 0.05) {
    path.push_back({x, 0.40 * std::sin(0.8 * x)});
  }
  return path;
}

struct TrackerBench {
  int iterations{0};
  Percentiles us{};
  double allocs_per_tick{0.0};
};

TrackerBench BenchTracker(int iterations) {
  TrackerConfig cfg;
  cfg.max_linear_vel = 0.17;
  cfg.min_linear_vel = 0.025;
  cfg.max_angular_vel = 1.0;
  cfg.max_linear_accel = 0.45;
  cfg.max_linear_decel = 0.70;
  cfg.max_angular_accel = 2.20;
  cfg.max_lateral_accel = 0.15;
  cfg.min_turning_radius_m = 0.70;
  cfg.allow_in_place_rotation_with_min_radius = true;
  cfg.goal_xy_tolerance = 0.024;
  cfg.goal_yaw_tolerance = 0.040;
  ExactPathTrackerCore tracker(cfg);
  const auto path = MakeCurvyPath();
  const double start_yaw = std::atan2(path[1].y - path[0].y, path[1].x - path[0].x);
  tracker.SetPath(path, 0.0);

  Pose2D pose{path[0].x, path[0].y, start_yaw};
  double prev_vx = 0.0;
  double prev_wz = 0.0;
  constexpr double kDt = 0.02;
  std::vector<double> samples;
  samples.reserve(static_cast<std::size_t>(iterations));
  std::size_t allocs = 0;
  for (int i = 0; i < iterations; ++i) {
    g_allocs.store(0, std::memory_order_relaxed);
    g_count_allocs = true;
    const auto t0 = Clock::now();
    const TrackerCommand cmd = tracker.ComputeVelocity(pose, kDt, prev_vx, prev_wz);
    const double elapsed = UsSince(t0);
    g_count_allocs = false;
    allocs += g_allocs.load(std::memory_order_relaxed);
    samples.push_back(elapsed);
    prev_vx = cmd.vx;
    prev_wz = cmd.wz;
    pose.yaw += cmd.wz * kDt;
    pose.x += cmd.vx * std::cos(pose.yaw) * kDt;
    pose.y += cmd.vx * std::sin(pose.yaw) * kDt;
  }
  TrackerBench out;
  out.iterations = iterations;
  out.us = Summarize(std::move(samples));
  out.allocs_per_tick = static_cast<double>(allocs) / static_cast<double>(std::max(1, iterations));
  return out;
}

struct ClearanceBench {
  int iterations{0};
  Percentiles us{};
  double cell_checks_per_tick{0.0};
  double cell_checks_per_sec_50hz{0.0};
  bool blocked{false};
};

void InflateBenchMap(std::vector<uint8_t>& map, int w, int h, double res, double ox,
                     double oy) {
  std::vector<Point2D> lethal;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      if (map[static_cast<std::size_t>(y) * w + x] >= 254) {
        lethal.push_back({ox + (x + 0.5) * res, oy + (y + 0.5) * res});
      }
    }
  }
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const std::size_t idx = static_cast<std::size_t>(y) * w + x;
      if (map[idx] >= 254) continue;
      const double wx = ox + (x + 0.5) * res;
      const double wy = oy + (y + 0.5) * res;
      double best = 1e9;
      for (const auto& p : lethal) best = std::min(best, std::hypot(wx - p.x, wy - p.y));
      if (best <= 0.224) {
        map[idx] = 253;
      } else if (best <= 0.55) {
        const double cost = 252.0 * std::exp(-8.0 * (best - 0.224));
        map[idx] = static_cast<uint8_t>(
            std::clamp(static_cast<int>(std::floor(cost)), 1, 252));
      }
    }
  }
}

ClearanceBench BenchClearance(const std::string& kind, int iterations) {
  const int w = 200, h = 200;
  const double res = 0.025;
  const double origin_x = -2.5, origin_y = -2.5;
  std::vector<uint8_t> map(static_cast<std::size_t>(w) * h, 0);
  auto set_wall = [&](int x0, int y0, int x1, int y1) {
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        if (x >= 0 && x < w && y >= 0 && y < h) map[y * w + x] = 254;
      }
    }
  };
  if (kind == "near_obstacle") {
    set_wall(90, 120, 140, 122);
    InflateBenchMap(map, w, h, res, origin_x, origin_y);
  } else if (kind == "narrow_corridor") {
    set_wall(0, 120, w - 1, 122);
    set_wall(0, 77, w - 1, 79);
    InflateBenchMap(map, w, h, res, origin_x, origin_y);
  }
  std::vector<Point2D> footprint = {
      {0.394, 0.224}, {0.394, -0.224}, {-0.394, -0.224}, {-0.394, 0.224}};
  ForwardClearanceChecker checker;
  checker.Configure(res, 0.55, 8.0);
  checker.SetFootprint(footprint);
  std::vector<double> samples;
  samples.reserve(static_cast<std::size_t>(iterations));
  std::size_t checks = 0;
  bool blocked = false;
  for (int i = 0; i < iterations; ++i) {
    std::size_t tick_checks = 0;
    const auto t0 = Clock::now();
    const auto out = checker.Evaluate(map.data(), w, h, origin_x, origin_y, 0.2, 0.0, 0.0,
                                      0.17, 0.0, 0.65, &tick_checks);
    samples.push_back(UsSince(t0));
    checks += tick_checks;
    blocked = out.blocked;
  }
  ClearanceBench bench;
  bench.iterations = iterations;
  bench.us = Summarize(std::move(samples));
  bench.cell_checks_per_tick = static_cast<double>(checks) / static_cast<double>(iterations);
  bench.cell_checks_per_sec_50hz = bench.cell_checks_per_tick * 50.0;
  bench.blocked = blocked;
  return bench;
}

struct PlannerBench {
  std::string grid;
  double ms{0.0};
  int expanded_nodes{0};
  bool success{false};
  std::size_t poses{0};
  double path_length_m{0.0};
};

PlannerBench BenchPlanner(int edge, int repeats) {
  std::vector<uint8_t> data(static_cast<std::size_t>(edge) * edge, 0);
  auto set_wall = [&](int x0, int y0, int x1, int y1) {
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        data[static_cast<std::size_t>(y) * edge + x] = 254;
      }
    }
  };
  set_wall(edge * 4 / 10, 0, edge * 4 / 10 + 2, edge * 65 / 100);
  set_wall(edge * 65 / 100, edge * 35 / 100, edge * 65 / 100 + 2, edge - 1);
  CostGridView grid{data.data(), edge, edge, 0.05, 0.0, 0.0};
  const double max_coord = static_cast<double>(edge) * 0.05;
  const Point2D start{0.5, 0.5};
  const Point2D goal{max_coord - 1.0, max_coord - 1.0};
  PlannerConfig cfg;
  cfg.safety_cost = 175;
  cfg.sample_spacing_m = 0.015;
  cfg.min_turning_radius_m = 0.90;
  std::vector<double> times;
  PlannerBench out;
  for (int r = 0; r < repeats; ++r) {
    const auto t0 = Clock::now();
    const PlanResult res = PlanShortestSmoothPath(grid, start, goal, cfg);
    times.push_back(std::chrono::duration<double, std::milli>(Clock::now() - t0).count());
    out.expanded_nodes = res.expanded_nodes;
    out.success = res.success;
    out.poses = res.poses.size();
    out.path_length_m = res.path_length_m;
  }
  std::sort(times.begin(), times.end());
  out.grid = std::to_string(edge) + "x" + std::to_string(edge);
  out.ms = times[times.size() / 2];
  return out;
}

}  // namespace bench
}  // namespace umeonigiri_autonomy
