// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/coverage_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace umeonigiri_webnav {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kSegmentStepM = 1.25;
constexpr double kIsoEigenRatio = 1.15;
constexpr double kAxisSnapRad = 3.0 * kPi / 180.0;

inline bool IsFreeCell(int8_t val) noexcept {
  return val >= 0 && val < 50;
}

inline double WrapPi(double a) noexcept {
  return std::remainder(a, 2.0 * kPi);
}

inline double Dist2D(double ax, double ay, double bx, double by) noexcept {
  return std::hypot(ax - bx, ay - by);
}

struct SafeGrid {
  int w = 0, h = 0;
  int r_min = 0, r_max = -1, c_min = 0, c_max = -1;
  double res = 0.05, ox = 0.0, oy = 0.0;
  std::vector<uint8_t> mask;

  bool IsSafe(double wx, double wy) const noexcept {
    const int c = static_cast<int>(std::floor((wx - ox) / res));
    const int r = static_cast<int>(std::floor((wy - oy) / res));
    if (r < r_min || r > r_max || c < c_min || c > c_max) return false;
    return mask[static_cast<std::size_t>(r) * w + c] != 0;
  }
};

SafeGrid BuildSafeGrid(const nav_msgs::msg::OccupancyGrid& grid, double eff_clearance) {
  SafeGrid sg;
  sg.w = static_cast<int>(grid.info.width);
  sg.h = static_cast<int>(grid.info.height);
  sg.res = grid.info.resolution;
  sg.ox = grid.info.origin.position.x;
  sg.oy = grid.info.origin.position.y;
  const double min_px = eff_clearance / sg.res;
  const double min_sq = min_px * min_px;
  const int rad = static_cast<int>(std::ceil(min_px - 1e-6));
  if (rad * 2 >= sg.h || rad * 2 >= sg.w) return sg;

  std::vector<int> dx_lim(static_cast<std::size_t>(rad + 1), -1);
  for (int dy = 0; dy <= rad; ++dy) {
    const double rem = min_sq - static_cast<double>(dy) * dy;
    if (rem > 1e-9) {
      dx_lim[static_cast<std::size_t>(dy)] =
          static_cast<int>(std::ceil(std::sqrt(rem) - 1e-6)) - 1;
    }
  }
  dx_lim[0] = std::max(0, dx_lim[0]);

  const int8_t* data = grid.data.data();
  std::vector<uint8_t> row_done(static_cast<std::size_t>(sg.h), 0);
  std::vector<int16_t> hdist(static_cast<std::size_t>(sg.h) * sg.w, 0);
  auto ensure_row = [&](int r) -> const int16_t* {
    int16_t* dst = hdist.data() + static_cast<std::size_t>(r) * sg.w;
    if (row_done[static_cast<std::size_t>(r)]) return dst;
    const int8_t* src = data + static_cast<std::size_t>(r) * sg.w;
    int16_t d = 0;
    for (int c = 0; c < sg.w; ++c) {
      d = IsFreeCell(src[c]) ? static_cast<int16_t>(std::min<int>(d + 1, 32766)) : int16_t{0};
      dst[c] = d;
    }
    d = 0;
    for (int c = sg.w - 1; c >= 0; --c) {
      d = IsFreeCell(src[c]) ? static_cast<int16_t>(std::min<int>(d + 1, 32766)) : int16_t{0};
      if (d < dst[c]) dst[c] = d;
    }
    row_done[static_cast<std::size_t>(r)] = 1;
    return dst;
  };

  sg.mask.assign(static_cast<std::size_t>(sg.h) * sg.w, 0);
  sg.r_min = sg.h;
  sg.r_max = -1;
  sg.c_min = sg.w;
  sg.c_max = -1;
  const int req0 = dx_lim[0] + 1;
  for (int r = rad; r < sg.h - rad; ++r) {
    const int16_t* center = ensure_row(r);
    uint8_t* out = sg.mask.data() + static_cast<std::size_t>(r) * sg.w;
    int lo = sg.w, hi = -1;
    for (int c = rad; c < sg.w - rad; ++c) {
      if (center[c] >= req0) {
        out[c] = 1;
        if (c < lo) lo = c;
        hi = c;
      }
    }
    if (hi < lo) continue;
    for (int dy = 1; dy <= rad && lo <= hi; ++dy) {
      const int req = dx_lim[static_cast<std::size_t>(dy)] + 1;
      if (req <= 0) continue;
      const int16_t* up = ensure_row(r - dy);
      const int16_t* dn = ensure_row(r + dy);
      int nlo = sg.w, nhi = -1;
      for (int c = lo; c <= hi; ++c) {
        if (!out[c]) continue;
        if (up[c] < req || dn[c] < req) {
          out[c] = 0;
        } else {
          if (c < nlo) nlo = c;
          nhi = c;
        }
      }
      lo = nlo;
      hi = nhi;
    }
    if (lo <= hi) {
      sg.r_min = std::min(sg.r_min, r);
      sg.r_max = std::max(sg.r_max, r);
      sg.c_min = std::min(sg.c_min, lo);
      sg.c_max = std::max(sg.c_max, hi);
    }
  }
  return sg;
}

// Compute principal sweep angle via 2D PCA on safe floor cells; snap isotropic or
// nearly axis-aligned rooms so square/rectangular maps stay cleanly aligned to walls.
void ComputePrincipalFrame(const SafeGrid& sg, double& mx, double& my, double& theta) {
  double sx = 0.0, sy = 0.0;
  std::size_t cnt = 0;
  for (int r = sg.r_min; r <= sg.r_max; ++r) {
    const uint8_t* row = sg.mask.data() + static_cast<std::size_t>(r) * sg.w;
    const double wy = sg.oy + (static_cast<double>(r) + 0.5) * sg.res;
    for (int c = sg.c_min; c <= sg.c_max; ++c) {
      if (!row[c]) continue;
      sx += sg.ox + (static_cast<double>(c) + 0.5) * sg.res;
      sy += wy;
      ++cnt;
    }
  }
  mx = (cnt > 0) ? (sx / static_cast<double>(cnt)) : 0.0;
  my = (cnt > 0) ? (sy / static_cast<double>(cnt)) : 0.0;
  theta = 0.0;
  if (cnt < 4) return;

  double cxx = 0.0, cxy = 0.0, cyy = 0.0;
  for (int r = sg.r_min; r <= sg.r_max; ++r) {
    const uint8_t* row = sg.mask.data() + static_cast<std::size_t>(r) * sg.w;
    const double dy = sg.oy + (static_cast<double>(r) + 0.5) * sg.res - my;
    for (int c = sg.c_min; c <= sg.c_max; ++c) {
      if (!row[c]) continue;
      const double dx = sg.ox + (static_cast<double>(c) + 0.5) * sg.res - mx;
      cxx += dx * dx;
      cxy += dx * dy;
      cyy += dy * dy;
    }
  }
  const double tr = cxx + cyy;
  const double diff = cxx - cyy;
  const double disc = std::hypot(diff, 2.0 * cxy);
  const double l_max = 0.5 * (tr + disc);
  const double l_min = std::max(0.0, 0.5 * (tr - disc));
  if (l_min > 1e-12 && (l_max / l_min) < kIsoEigenRatio) {
    theta = 0.0;
    return;
  }
  theta = 0.5 * std::atan2(2.0 * cxy, diff);
  if (std::abs(theta) < kAxisSnapRad) {
    theta = 0.0;
  } else if (std::abs(std::abs(theta) - 0.5 * kPi) < kAxisSnapRad) {
    theta = 0.5 * kPi;
  }
}

struct RowSeg {
  double v = 0.0;
  double u0 = 0.0;
  double u1 = 0.0;
};

struct CellChain {
  std::vector<Waypoint> wps;
};

struct CellOrderEntry {
  std::size_t idx = 0;
  bool rev = false;
};

std::pair<double, double> ChainEndpoint(const CellChain& c, bool at_end) noexcept {
  const auto& wp = at_end ? c.wps.back() : c.wps.front();
  return {wp.x, wp.y};
}

double TourTransitCost(const std::vector<CellChain>& cells,
                       const std::vector<CellOrderEntry>& ord,
                       std::optional<std::pair<double, double>> start_xy) noexcept {
  if (ord.empty()) return 0.0;
  double total = 0.0;
  if (start_xy.has_value()) {
    const auto [ex, ey] = ChainEndpoint(cells[ord[0].idx], ord[0].rev);
    total += Dist2D(start_xy->first, start_xy->second, ex, ey);
  }
  for (std::size_t i = 0; i + 1 < ord.size(); ++i) {
    const auto [ax, ay] = ChainEndpoint(cells[ord[i].idx], !ord[i].rev);
    const auto [bx, by] = ChainEndpoint(cells[ord[i + 1].idx], ord[i + 1].rev);
    total += Dist2D(ax, ay, bx, by);
  }
  return total;
}

std::vector<CellOrderEntry> OptimizeCellOrder(
    const std::vector<CellChain>& cells,
    std::optional<std::pair<double, double>> start_xy) {
  const std::size_t m = cells.size();
  if (m == 0) return {};
  std::vector<uint8_t> used(m, 0);
  std::vector<CellOrderEntry> ord;
  ord.reserve(m);

  // Pick initial cell + orientation closest to start_xy (or cell 0 normal if unset).
  std::size_t first = 0;
  bool first_rev = false;
  if (start_xy.has_value()) {
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < m; ++i) {
      for (int r = 0; r < 2; ++r) {
        const auto [x, y] = ChainEndpoint(cells[i], r == 1);
        const double d = Dist2D(start_xy->first, start_xy->second, x, y);
        if (d < best) {
          best = d;
          first = i;
          first_rev = (r == 1);
        }
      }
    }
  }
  used[first] = 1;
  ord.push_back({first, first_rev});

  while (ord.size() < m) {
    const auto [cx, cy] = ChainEndpoint(cells[ord.back().idx], !ord.back().rev);
    std::size_t best_i = 0;
    bool best_rev = false;
    double best_d = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < m; ++i) {
      if (used[i]) continue;
      for (int r = 0; r < 2; ++r) {
        const auto [nx, ny] = ChainEndpoint(cells[i], r == 1);
        const double d = Dist2D(cx, cy, nx, ny);
        if (d < best_d) {
          best_d = d;
          best_i = i;
          best_rev = (r == 1);
        }
      }
    }
    used[best_i] = 1;
    ord.push_back({best_i, best_rev});
  }

  // 2-opt refinement over cell order and per-cell traversal direction.
  double best_cost = TourTransitCost(cells, ord, start_xy);
  for (int pass = 0; pass < 32; ++pass) {
    bool improved = false;
    for (std::size_t i = 0; i < m; ++i) {
      ord[i].rev = !ord[i].rev;
      const double c_flip = TourTransitCost(cells, ord, start_xy);
      if (c_flip + 1e-6 < best_cost) {
        best_cost = c_flip;
        improved = true;
      } else {
        ord[i].rev = !ord[i].rev;
      }
    }
    for (std::size_t i = 0; i + 1 < m; ++i) {
      for (std::size_t j = i + 1; j < m; ++j) {
        std::reverse(ord.begin() + static_cast<std::ptrdiff_t>(i),
                     ord.begin() + static_cast<std::ptrdiff_t>(j + 1));
        for (std::size_t k = i; k <= j; ++k) ord[k].rev = !ord[k].rev;
        const double c_swap = TourTransitCost(cells, ord, start_xy);
        if (c_swap + 1e-6 < best_cost) {
          best_cost = c_swap;
          improved = true;
        } else {
          for (std::size_t k = i; k <= j; ++k) ord[k].rev = !ord[k].rev;
          std::reverse(ord.begin() + static_cast<std::ptrdiff_t>(i),
                       ord.begin() + static_cast<std::ptrdiff_t>(j + 1));
        }
      }
    }
    if (!improved) break;
  }
  return ord;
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
  if (w <= 2 || h <= 2 || !std::isfinite(res) || res <= 1e-6 ||
      !std::isfinite(spacing_m) || !std::isfinite(clearance_m) ||
      !std::isfinite(grid.info.origin.position.x) ||
      !std::isfinite(grid.info.origin.position.y) ||
      grid.data.size() < static_cast<std::size_t>(w) * static_cast<std::size_t>(h)) {
    return {};
  }

  const double eff_spacing = std::clamp(spacing_m, kMinCoverageSpacingM, kMaxCoverageSpacingM);
  const double eff_clearance =
      std::clamp(clearance_m, kMinCoverageClearanceM, kMaxCoverageClearanceM);
  const SafeGrid sg = BuildSafeGrid(grid, eff_clearance);
  if (sg.r_max < sg.r_min || sg.c_max < sg.c_min) return {};

  double mx = 0.0, my = 0.0, theta = 0.0;
  ComputePrincipalFrame(sg, mx, my, theta);
  const double ct = std::cos(theta);
  const double st = std::sin(theta);

  double u_min = std::numeric_limits<double>::infinity();
  double u_max = -std::numeric_limits<double>::infinity();
  double v_min = std::numeric_limits<double>::infinity();
  double v_max = -std::numeric_limits<double>::infinity();
  for (int r = sg.r_min; r <= sg.r_max; ++r) {
    const uint8_t* row = sg.mask.data() + static_cast<std::size_t>(r) * sg.w;
    const double dy = sg.oy + (static_cast<double>(r) + 0.5) * sg.res - my;
    for (int c = sg.c_min; c <= sg.c_max; ++c) {
      if (!row[c]) continue;
      const double dx = sg.ox + (static_cast<double>(c) + 0.5) * sg.res - mx;
      const double u = dx * ct + dy * st;
      const double v = -dx * st + dy * ct;
      u_min = std::min(u_min, u);
      u_max = std::max(u_max, u);
      v_min = std::min(v_min, v);
      v_max = std::max(v_max, v);
    }
  }
  if (!std::isfinite(u_min) || !std::isfinite(v_min)) return {};

  std::vector<double> scan_vs;
  for (double v = v_min; v <= v_max + 1e-6; v += eff_spacing) {
    scan_vs.push_back(std::min(v, v_max));
  }
  if (scan_vs.empty() || scan_vs.back() < v_max - eff_spacing / 3.0) {
    scan_vs.push_back(v_max);
  }

  // Boustrophedon cell decomposition along rotated scanlines.
  std::vector<std::vector<RowSeg>> all_cells;
  std::vector<std::size_t> active_cells;
  const double u_step = 0.5 * sg.res;
  for (double v : scan_vs) {
    std::vector<RowSeg> segs;
    bool in_seg = false;
    double seg_u0 = 0.0, seg_u1 = 0.0;
    for (double u = u_min; u <= u_max + 0.5 * u_step; u += u_step) {
      const double uc = std::min(u, u_max);
      const double wx = mx + uc * ct - v * st;
      const double wy = my + uc * st + v * ct;
      if (sg.IsSafe(wx, wy)) {
        if (!in_seg) {
          in_seg = true;
          seg_u0 = uc;
        }
        seg_u1 = uc;
      } else if (in_seg) {
        segs.push_back({v, seg_u0, seg_u1});
        in_seg = false;
      }
    }
    if (in_seg) segs.push_back({v, seg_u0, seg_u1});

    std::vector<int> prev_ov(active_cells.size(), 0);
    std::vector<int> cur_ov(segs.size(), 0);
    std::vector<int> prev_match(active_cells.size(), -1);
    for (std::size_t pi = 0; pi < active_cells.size(); ++pi) {
      const auto& last = all_cells[active_cells[pi]].back();
      for (std::size_t si = 0; si < segs.size(); ++si) {
        if (std::max(last.u0, segs[si].u0) <= std::min(last.u1, segs[si].u1) + sg.res) {
          ++prev_ov[pi];
          ++cur_ov[si];
          prev_match[pi] = static_cast<int>(si);
        }
      }
    }

    std::vector<std::size_t> next_active;
    std::vector<uint8_t> seg_assigned(segs.size(), 0);
    for (std::size_t pi = 0; pi < active_cells.size(); ++pi) {
      const int si = prev_match[pi];
      if (prev_ov[pi] == 1 && si >= 0 && cur_ov[static_cast<std::size_t>(si)] == 1) {
        all_cells[active_cells[pi]].push_back(segs[static_cast<std::size_t>(si)]);
        next_active.push_back(active_cells[pi]);
        seg_assigned[static_cast<std::size_t>(si)] = 1;
      }
    }
    for (std::size_t si = 0; si < segs.size(); ++si) {
      if (!seg_assigned[si]) {
        all_cells.push_back({segs[si]});
        next_active.push_back(all_cells.size() - 1);
      }
    }
    active_cells = std::move(next_active);
  }

  // Convert each cell into an alternating boustrophedon waypoint chain.
  const double yaw_fwd = WrapPi(theta);
  const double yaw_rev = WrapPi(theta + kPi);
  std::vector<CellChain> chains;
  chains.reserve(all_cells.size());
  for (const auto& cell : all_cells) {
    CellChain ch;
    for (std::size_t ri = 0; ri < cell.size(); ++ri) {
      const bool rev = (ri % 2 == 1);
      const double yaw = rev ? yaw_rev : yaw_fwd;
      const double span = std::max(0.0, cell[ri].u1 - cell[ri].u0);
      const int samples = std::max(1, static_cast<int>(std::floor(span / kSegmentStepM)));
      for (int k = 0; k <= samples; ++k) {
        const double frac = static_cast<double>(k) / static_cast<double>(samples);
        const double u = rev ? (cell[ri].u1 - span * frac) : (cell[ri].u0 + span * frac);
        const double wx = mx + u * ct - cell[ri].v * st;
        const double wy = my + u * st + cell[ri].v * ct;
        if (!ch.wps.empty() && Dist2D(ch.wps.back().x, ch.wps.back().y, wx, wy) < 0.15) continue;
        ch.wps.push_back(Waypoint{wx, wy, yaw, false});
      }
    }
    if (!ch.wps.empty()) chains.push_back(std::move(ch));
  }
  if (chains.empty()) return {};

  const auto order = OptimizeCellOrder(chains, start_xy);
  std::vector<Waypoint> waypoints;
  for (const auto& entry : order) {
    const auto& src = chains[entry.idx].wps;
    if (!entry.rev) {
      for (const auto& wp : src) waypoints.push_back(wp);
    } else {
      for (auto it = src.rbegin(); it != src.rend(); ++it) {
        waypoints.push_back(Waypoint{it->x, it->y, WrapPi(it->yaw + kPi), false});
      }
    }
  }

  if (eff_spacing < 1.80) {
    for (std::size_t i = 0; i + 1 < waypoints.size(); ++i) {
      if (std::abs(WrapPi(waypoints[i + 1].yaw - waypoints[i].yaw)) > 1.5) {
        waypoints[i].stop = true;
      }
    }
  }
  if (!waypoints.empty()) waypoints.back().stop = false;
  return waypoints;
}

}  // namespace umeonigiri_webnav
