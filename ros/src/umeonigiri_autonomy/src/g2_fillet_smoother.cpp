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
                           uint8_t allowed_cost, bool allow_unknown,
                           const std::vector<Point2D>& footprint_perimeter) {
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
    if (!footprint_perimeter.empty()) {
      const double dn = std::hypot(d.x, d.y);
      const double cos_y = (dn > 1e-9) ? (d.x / dn) : 1.0;
      const double sin_y = (dn > 1e-9) ? (d.y / dn) : 0.0;
      if (!FootprintPoseClear(g, p.x, p.y, cos_y, sin_y, footprint_perimeter, allow_unknown)) {
        return false;
      }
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

void BuildSmoothedPoses(const CostGridView& grid, const std::vector<Point2D>& poly,
                        const PlannerConfig& cfg, PlanResult& result) {
  const bool adaptive_sampling = cfg.sample_spacing_m <= 0.02;
  const double straight_spacing =
      adaptive_sampling ? 0.05 : std::max(0.005, cfg.sample_spacing_m);
  const double fillet_spacing =
      adaptive_sampling ? 0.005 : std::max(0.005, cfg.sample_spacing_m);
  struct CornerFillet {
    bool active{false};
    std::array<Point2D, 6> q{};
  };
  const std::size_t m = poly.size();
  std::vector<CornerFillet> fillets(m);

  if (m >= 3 && cfg.smooth_iterations > 0) {
    const std::vector<Point2D> footprint_perimeter =
        BuildFootprintPerimeter(cfg.footprint, grid.resolution);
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
        if (FilletIsCollisionFree(grid, q_hi, cost_limit, cfg.allow_unknown, footprint_perimeter)) {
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
          if (FilletIsCollisionFree(grid, q_mid, cost_limit, cfg.allow_unknown, footprint_perimeter)) {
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
      // Prefer fillets that stay within safety_cost clearance; in tight gaps allow a modest
      // cost margin above safety_cost without cutting right up to obstacle_cost (253 / 0 mm).
      double best_d = find_best_fillet(cfg.safety_cost, best_q);
      if (best_d < std::min(0.25, 0.5 * d_max)) {
        const uint8_t fallback_cost = static_cast<uint8_t>(std::min<int>(
            cfg.obstacle_cost, std::min<int>(215, static_cast<int>(cfg.safety_cost) + 45)));
        if (fallback_cost > cfg.safety_cost) {
          std::array<Point2D, 6> fallback_q{};
          const double fallback_d = find_best_fillet(fallback_cost, fallback_q);
          if (fallback_d > best_d) {
            best_d = fallback_d;
            best_q = fallback_q;
          }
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
  const double min_step2 = (0.25 * fillet_spacing) * (0.25 * fillet_spacing);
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
    const int segs = std::max(1, static_cast<int>(std::ceil(len / straight_spacing)));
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
        const int segs = std::max(8, static_cast<int>(std::ceil(approx_len / fillet_spacing)));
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
}

}  // namespace planner_detail
}  // namespace umeonigiri_autonomy
