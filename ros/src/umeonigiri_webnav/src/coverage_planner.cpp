// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/coverage_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace umeonigiri_webnav {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kSegmentStepM = 1.25;

double Dist(const Waypoint& a, double bx, double by) {
  return std::hypot(a.x - bx, a.y - by);
}

}  // namespace

std::vector<Waypoint> PlanFloorCoverage(
    const nav_msgs::msg::OccupancyGrid& grid,
    double spacing_m,
    double clearance_m,
    std::optional<std::pair<double, double>> start_xy) {
  const int w = static_cast<int>(grid.info.width);
  const int h = static_cast<int>(grid.info.height);
  const double res = grid.info.resolution;
  if (w <= 2 || h <= 2 || res <= 1e-6 ||
      static_cast<int>(grid.data.size()) < w * h) {
    return {};
  }

  const double eff_spacing = std::clamp(spacing_m, 0.20, 2.0);
  const double eff_clearance = std::clamp(clearance_m, 0.10, 1.5);

  // Free cells (0 <= v < 50) are 255; obstacles (>= 50) and unknown (-1) are 0.
  cv::Mat free_mask(h, w, CV_8UC1, cv::Scalar(0));
  for (int r = 0; r < h; ++r) {
    uint8_t* dst = free_mask.ptr<uint8_t>(r);
    const int base = r * w;
    for (int c = 0; c < w; ++c) {
      const int8_t val = grid.data[static_cast<std::size_t>(base + c)];
      if (val >= 0 && val < 50) {
        dst[c] = 255;
      }
    }
  }

  // Exact Euclidean distance to nearest obstacle/unknown cell in pixels.
  cv::Mat dist_px;
  cv::distanceTransform(free_mask, dist_px, cv::DIST_L2, 5);
  const float min_dist_px = static_cast<float>(eff_clearance / res);

  int r_min = h;
  int r_max = -1;
  for (int r = 0; r < h; ++r) {
    const float* drow = dist_px.ptr<float>(r);
    for (int c = 0; c < w; ++c) {
      if (drow[c] >= min_dist_px) {
        r_min = std::min(r_min, r);
        r_max = std::max(r_max, r);
      }
    }
  }
  if (r_max < r_min) {
    return {};
  }

  const int row_step = std::max(1, static_cast<int>(std::lround(eff_spacing / res)));
  const int col_step = std::max(1, static_cast<int>(std::lround(kSegmentStepM / res)));
  const double ox = grid.info.origin.position.x;
  const double oy = grid.info.origin.position.y;

  auto cell_to_world = [&](int r, int c) -> std::pair<double, double> {
    return {ox + (static_cast<double>(c) + 0.5) * res,
            oy + (static_cast<double>(r) + 0.5) * res};
  };

  std::vector<Waypoint> waypoints;
  int row_idx = 0;

  // Sweep every scanline; always include r_max so the far edge is covered too.
  std::vector<int> scan_rows;
  for (int r = r_min; r <= r_max; r += row_step) {
    scan_rows.push_back(r);
  }
  if (scan_rows.empty() || scan_rows.back() < r_max - row_step / 3) {
    scan_rows.push_back(r_max);
  }

  for (int r : scan_rows) {
    const float* drow = dist_px.ptr<float>(r);
    std::vector<std::pair<int, int>> segments;
    int c = 0;
    while (c < w) {
      while (c < w && drow[c] < min_dist_px) ++c;
      if (c >= w) break;
      const int c0 = c;
      while (c < w && drow[c] >= min_dist_px) ++c;
      const int c1 = c - 1;
      segments.emplace_back(c0, c1);
    }
    if (segments.empty()) continue;

    const bool reverse_row = (row_idx % 2 == 1);
    const double yaw = reverse_row ? kPi : 0.0;
    if (reverse_row) {
      std::reverse(segments.begin(), segments.end());
    }

    for (const auto& [c0, c1] : segments) {
      const int span = c1 - c0;
      const int samples = std::max(1, span / col_step);
      if (!reverse_row) {
        for (int k = 0; k <= samples; ++k) {
          const int cc = (k == samples) ? c1 : (c0 + (span * k) / samples);
          const auto [wx, wy] = cell_to_world(r, cc);
          if (!waypoints.empty() && Dist(waypoints.back(), wx, wy) < 0.15) continue;
          waypoints.push_back(Waypoint{wx, wy, yaw});
        }
      } else {
        for (int k = 0; k <= samples; ++k) {
          const int cc = (k == samples) ? c0 : (c1 - (span * k) / samples);
          const auto [wx, wy] = cell_to_world(r, cc);
          if (!waypoints.empty() && Dist(waypoints.back(), wx, wy) < 0.15) continue;
          waypoints.push_back(Waypoint{wx, wy, yaw});
        }
      }
    }
    ++row_idx;
  }

  // Start from whichever end of the sweep is closer to the robot's current pose.
  if (start_xy.has_value() && waypoints.size() >= 2) {
    const double d_front = Dist(waypoints.front(), start_xy->first, start_xy->second);
    const double d_back = Dist(waypoints.back(), start_xy->first, start_xy->second);
    if (d_back < d_front) {
      std::reverse(waypoints.begin(), waypoints.end());
      for (auto& wp : waypoints) {
        wp.yaw = std::remainder(wp.yaw + kPi, 2.0 * kPi);
      }
    }
  }

  return waypoints;
}

}  // namespace umeonigiri_webnav
