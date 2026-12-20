// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/coverage_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace umeonigiri_webnav {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kSegmentStepM = 1.25;

double Dist(const Waypoint& a, double bx, double by) noexcept {
  return std::hypot(a.x - bx, a.y - by);
}

inline bool IsFreeCell(int8_t val) noexcept {
  return val >= 0 && val < 50;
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
  if (w <= 2 || h <= 2 ||
      !std::isfinite(res) || res <= 1e-6 ||
      !std::isfinite(spacing_m) || !std::isfinite(clearance_m) ||
      !std::isfinite(grid.info.origin.position.x) ||
      !std::isfinite(grid.info.origin.position.y) ||
      grid.data.size() < static_cast<std::size_t>(w) * static_cast<std::size_t>(h)) {
    return {};
  }

  const double eff_spacing =
      std::clamp(spacing_m, kMinCoverageSpacingM, kMaxCoverageSpacingM);
  const double eff_clearance =
      std::clamp(clearance_m, kMinCoverageClearanceM, kMaxCoverageClearanceM);
  const double min_dist_px = eff_clearance / res;
  const double min_dist_sq = min_dist_px * min_dist_px;
  const int rad = static_cast<int>(std::ceil(min_dist_px - 1e-6));
  if (rad * 2 >= h || rad * 2 >= w) {
    return {};
  }

  // Precompute exact L2 horizontal half-width dx_lim[|dy|] for each vertical offset dy in [-rad, rad].
  // A cell (r, c) has exact Euclidean clearance >= min_dist_px iff for every dy with |dy| <= rad,
  // all cells (r + dy, c + dx) with |dx| <= dx_lim[|dy|] are free (i.e. 1D horizontal clearance > dx_lim[|dy|]).
  std::vector<int> dx_lim(static_cast<std::size_t>(rad + 1), -1);
  for (int dy = 0; dy <= rad; ++dy) {
    const double rem = min_dist_sq - static_cast<double>(dy) * static_cast<double>(dy);
    if (rem > 1e-9) {
      dx_lim[static_cast<std::size_t>(dy)] =
          static_cast<int>(std::ceil(std::sqrt(rem) - 1e-6)) - 1;
    }
  }
  // At dy == 0 the center cell itself must always be free, even when the clearance is smaller
  // than one cell (tiny min_dist_sq previously left dx_lim[0] == -1 and req0 == 0, which made
  // every cell including obstacles pass the center-row test).
  dx_lim[0] = std::max(0, dx_lim[0]);

  // Lazily compute 1D horizontal clearance to nearest obstacle per row (O(w) per touched row).
  // hdist[r][c] = distance in cells to nearest non-free cell in row r (0 if non-free).
  const int8_t* const data = grid.data.data();
  std::vector<uint8_t> row_computed(static_cast<std::size_t>(h), 0);
  std::vector<int16_t> hdist(static_cast<std::size_t>(h) * static_cast<std::size_t>(w), 0);

  auto ensure_row = [&](int r) -> const int16_t* {
    int16_t* dst = hdist.data() + static_cast<std::size_t>(r) * w;
    if (row_computed[static_cast<std::size_t>(r)]) {
      return dst;
    }
    const int8_t* src = data + static_cast<std::size_t>(r) * w;
    int16_t d = 0;
    for (int c = 0; c < w; ++c) {
      d = IsFreeCell(src[c]) ? static_cast<int16_t>(std::min<int>(d + 1, 32766)) : int16_t{0};
      dst[c] = d;
    }
    d = 0;
    for (int c = w - 1; c >= 0; --c) {
      d = IsFreeCell(src[c]) ? static_cast<int16_t>(std::min<int>(d + 1, 32766)) : int16_t{0};
      if (d < dst[c]) {
        dst[c] = d;
      }
    }
    row_computed[static_cast<std::size_t>(r)] = 1;
    return dst;
  };

  // Evaluate exact L2 clearance for a single scanline row r into safe_row[0..w-1].
  std::vector<uint8_t> safe_row(static_cast<std::size_t>(w), 0);
  auto eval_scanline = [&](int r) -> bool {
    if (r < rad || r >= h - rad) {
      return false;
    }
    const int16_t* center = ensure_row(r);
    const int req0 = dx_lim[0] + 1;
    int active_lo = w;
    int active_hi = -1;
    for (int c = rad; c < w - rad; ++c) {
      if (center[c] >= req0) {
        safe_row[static_cast<std::size_t>(c)] = 1;
        if (c < active_lo) active_lo = c;
        active_hi = c;
      } else {
        safe_row[static_cast<std::size_t>(c)] = 0;
      }
    }
    if (active_hi < active_lo) {
      return false;
    }
    for (int dy = 1; dy <= rad; ++dy) {
      const int req = dx_lim[static_cast<std::size_t>(dy)] + 1;
      if (req <= 0) continue;
      const int16_t* up = ensure_row(r - dy);
      const int16_t* dn = ensure_row(r + dy);
      int next_lo = w;
      int next_hi = -1;
      for (int c = active_lo; c <= active_hi; ++c) {
        if (safe_row[static_cast<std::size_t>(c)]) {
          if (up[c] < req || dn[c] < req) {
            safe_row[static_cast<std::size_t>(c)] = 0;
          } else {
            if (c < next_lo) next_lo = c;
            next_hi = c;
          }
        }
      }
      if (next_hi < next_lo) {
        return false;
      }
      active_lo = next_lo;
      active_hi = next_hi;
    }
    return true;
  };

  // Find r_min and r_max by scanning inward from top and bottom (skips unknown margins instantly).
  int r_min = -1;
  for (int r = rad; r < h - rad; ++r) {
    if (eval_scanline(r)) {
      r_min = r;
      break;
    }
  }
  if (r_min < 0) {
    return {};
  }
  int r_max = r_min;
  for (int r = h - rad - 1; r > r_min; --r) {
    if (eval_scanline(r)) {
      r_max = r;
      break;
    }
  }

  const int row_step = std::max(1, static_cast<int>(std::lround(eff_spacing / res)));
  const int col_step = std::max(1, static_cast<int>(std::lround(kSegmentStepM / res)));
  const double ox = grid.info.origin.position.x;
  const double oy = grid.info.origin.position.y;

  auto cell_to_world = [&](int r, int c) -> std::pair<double, double> {
    return {ox + (static_cast<double>(c) + 0.5) * res,
            oy + (static_cast<double>(r) + 0.5) * res};
  };

  std::vector<int> scan_rows;
  for (int r = r_min; r <= r_max; r += row_step) {
    scan_rows.push_back(r);
  }
  if (scan_rows.empty() || scan_rows.back() < r_max - row_step / 3) {
    scan_rows.push_back(r_max);
  }

  std::vector<Waypoint> waypoints;
  std::vector<std::pair<int, int>> segments;
  int row_idx = 0;

  for (int r : scan_rows) {
    if (!eval_scanline(r)) {
      continue;
    }
    segments.clear();
    int c = rad;
    const int c_end = w - rad;
    while (c < c_end) {
      while (c < c_end && !safe_row[static_cast<std::size_t>(c)]) ++c;
      if (c >= c_end) break;
      const int c0 = c;
      while (c < c_end && safe_row[static_cast<std::size_t>(c)]) ++c;
      segments.emplace_back(c0, c - 1);
    }
    if (segments.empty()) continue;

    const bool reverse_row = (row_idx % 2 == 1);
    const double yaw = reverse_row ? kPi : 0.0;
    if (reverse_row) {
      std::reverse(segments.begin(), segments.end());
    }

    const std::size_t row_start_idx = waypoints.size();
    for (const auto& [c0, c1] : segments) {
      const int span = c1 - c0;
      const int samples = std::max(1, span / col_step);
      if (!reverse_row) {
        for (int k = 0; k <= samples; ++k) {
          const int cc = (k == samples) ? c1 : (c0 + (span * k) / samples);
          const auto [wx, wy] = cell_to_world(r, cc);
          if (!waypoints.empty() && Dist(waypoints.back(), wx, wy) < 0.15) continue;
          waypoints.push_back(Waypoint{wx, wy, yaw, false});
        }
      } else {
        for (int k = 0; k <= samples; ++k) {
          const int cc = (k == samples) ? c0 : (c1 - (span * k) / samples);
          const auto [wx, wy] = cell_to_world(r, cc);
          if (!waypoints.empty() && Dist(waypoints.back(), wx, wy) < 0.15) continue;
          waypoints.push_back(Waypoint{wx, wy, yaw, false});
        }
      }
    }
    // When lane spacing is tighter than 2 * R_min (1.80 m for 6W 4WS), mark row-end
    // turnaround waypoints as stop=true so the robot pivots cleanly instead of overshooting.
    if (eff_spacing < 1.80 && waypoints.size() > row_start_idx) {
      waypoints.back().stop = true;
    }
    ++row_idx;
  }

  if (!waypoints.empty()) {
    waypoints.back().stop = false;
  }

  if (start_xy.has_value() && waypoints.size() >= 2) {
    const double d_front = Dist(waypoints.front(), start_xy->first, start_xy->second);
    const double d_back = Dist(waypoints.back(), start_xy->first, start_xy->second);
    if (d_back < d_front) {
      std::reverse(waypoints.begin(), waypoints.end());
      for (auto& wp : waypoints) {
        wp.yaw = std::remainder(wp.yaw + kPi, 2.0 * kPi);
        wp.stop = false;
      }
      if (eff_spacing < 1.80) {
        for (std::size_t i = 0; i + 1 < waypoints.size(); ++i) {
          if (std::abs(std::remainder(waypoints[i + 1].yaw - waypoints[i].yaw, 2.0 * kPi)) > 1.5) {
            waypoints[i].stop = true;
          }
        }
      }
    }
  }

  return waypoints;
}

}  // namespace umeonigiri_webnav
