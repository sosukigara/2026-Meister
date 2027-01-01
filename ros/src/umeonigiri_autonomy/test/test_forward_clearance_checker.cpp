// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

#include "umeonigiri_autonomy/clearance_horizon.hpp"
#include "umeonigiri_autonomy/forward_clearance_checker.hpp"

namespace umeonigiri_autonomy {
namespace {

constexpr uint8_t kNoInfo = 255;
constexpr uint8_t kInscribed = 253;
constexpr uint8_t kLethal = 254;

struct RefResult {
  bool blocked{false};
  double speed_scale{1.0};
  std::size_t checks{0};
};

// Baseline e52b468 algorithm (fixed 0.05 s step, full perimeter resample every step).
RefResult ReferenceClearance(const std::vector<uint8_t>& map, int w, int h, double res,
                             double ox, double oy, double x, double y, double yaw, double vx,
                             double wz, double check_time,
                             const std::vector<Point2D>& footprint, double sim_dt = 0.05) {
  RefResult out;
  const double inv_res = 1.0 / res;
  auto to_cell = [&](double wx, double wy, std::size_t& mx, std::size_t& my) {
    const double fx = std::floor((wx - ox) * inv_res);
    const double fy = std::floor((wy - oy) * inv_res);
    if (fx < 0.0 || fy < 0.0 || fx >= w || fy >= h) return false;
    mx = static_cast<std::size_t>(fx);
    my = static_cast<std::size_t>(fy);
    return true;
  };
  std::size_t mx0 = 0, my0 = 0;
  uint8_t c0 = 0;
  bool start_in_collision = false;
  if (to_cell(x, y, mx0, my0)) {
    ++out.checks;
    c0 = map[my0 * static_cast<std::size_t>(w) + mx0];
    start_in_collision = (c0 != kNoInfo) && (c0 >= kInscribed);
  }
  const int steps = std::max(1, static_cast<int>(std::ceil(check_time / sim_dt)));
  const double dyaw = wz * sim_dt;
  const double ds = vx * sim_dt;
  const double cos_d = std::cos(dyaw);
  const double sin_d = std::sin(dyaw);
  double cos_mid = std::cos(yaw + 0.5 * dyaw);
  double sin_mid = std::sin(yaw + 0.5 * dyaw);
  double sim_yaw = yaw;
  uint8_t max_cost = 0;
  for (int i = 1; i <= steps; ++i) {
    x += ds * cos_mid;
    y += ds * sin_mid;
    sim_yaw += dyaw;
    const double nc = cos_mid * cos_d - sin_mid * sin_d;
    const double ns = sin_mid * cos_d + cos_mid * sin_d;
    cos_mid = nc;
    sin_mid = ns;
    std::size_t mx = 0, my = 0;
    if (!to_cell(x, y, mx, my)) break;
    ++out.checks;
    const uint8_t c = map[my * static_cast<std::size_t>(w) + mx];
    if (c != kNoInfo) {
      if (c >= kInscribed) {
        if (!(start_in_collision && i <= 2 && c < c0)) {
          out.blocked = true;
          out.speed_scale = 0.0;
          return out;
        }
      } else if (c > max_cost) {
        max_cost = c;
      }
    }
    const double cy = std::cos(sim_yaw);
    const double sy = std::sin(sim_yaw);
    const std::size_t n = footprint.size();
    for (std::size_t idx = 0; idx < n; ++idx) {
      const Point2D& pt = footprint[idx];
      const Point2D& next = footprint[(idx + 1) % n];
      const double edge_len = std::hypot(next.x - pt.x, next.y - pt.y);
      const int edge_steps = std::max(1, static_cast<int>(std::ceil(edge_len / res)));
      for (int k = 0; k < edge_steps; ++k) {
        const double t = static_cast<double>(k) / edge_steps;
        const double px = pt.x + t * (next.x - pt.x);
        const double py = pt.y + t * (next.y - pt.y);
        const double fx = x + px * cy - py * sy;
        const double fy = y + px * sy + py * cy;
        std::size_t fmx = 0, fmy = 0;
        if (to_cell(fx, fy, fmx, fmy)) {
          ++out.checks;
          const uint8_t fc = map[fmy * static_cast<std::size_t>(w) + fmx];
          if (fc != kNoInfo && fc >= kLethal) {
            out.blocked = true;
            out.speed_scale = 0.0;
            return out;
          }
        }
      }
    }
  }
  if (max_cost >= 200) {
    const double frac = static_cast<double>(max_cost - 200) / 53.0;
    out.speed_scale = std::clamp(1.0 - 0.65 * frac, 0.35, 1.0);
  }
  return out;
}

std::vector<Point2D> RectFootprint() {
  return {{0.394, 0.224}, {0.394, -0.224}, {-0.394, -0.224}, {-0.394, 0.224}};
}

void InflateCosts(std::vector<uint8_t>& map, int w, int h, double res, double ox, double oy,
                  double inflation_radius = 0.55, double inscribed_radius = 0.224,
                  double k_scale = 8.0) {
  std::vector<Point2D> lethal;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      if (map[static_cast<std::size_t>(y) * w + x] >= kLethal) {
        lethal.push_back({ox + (x + 0.5) * res, oy + (y + 0.5) * res});
      }
    }
  }
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const std::size_t idx = static_cast<std::size_t>(y) * w + x;
      if (map[idx] >= kLethal) continue;
      const double wx = ox + (x + 0.5) * res;
      const double wy = oy + (y + 0.5) * res;
      double best = 1e9;
      for (const auto& p : lethal) best = std::min(best, std::hypot(wx - p.x, wy - p.y));
      if (best <= inscribed_radius) {
        map[idx] = kInscribed;
      } else if (best <= inflation_radius) {
        const double cost = 252.0 * std::exp(-k_scale * (best - inscribed_radius));
        map[idx] = static_cast<uint8_t>(std::clamp(static_cast<int>(std::floor(cost)), 1, 252));
      }
    }
  }
}

void SetWall(std::vector<uint8_t>& map, int w, int h, int x0, int y0, int x1, int y1) {
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      if (x >= 0 && x < w && y >= 0 && y < h) {
        map[static_cast<std::size_t>(y) * w + x] = kLethal;
      }
    }
  }
}

TEST(ForwardClearanceCheckerTest, ReverseSweepNeverExpandsConfiguredPredictionHorizon) {
  EXPECT_DOUBLE_EQ(ReverseClearanceHorizon(0.65, -0.05), 0.65);
  EXPECT_DOUBLE_EQ(ReverseClearanceHorizon(0.65, -0.40), 0.50);
}

TEST(ForwardClearanceCheckerTest, PruningFreeSpaceCutsChecksByMoreThan100x) {
  const int w = 200, h = 200;
  const double res = 0.025, ox = -2.5, oy = -2.5;
  std::vector<uint8_t> map(static_cast<std::size_t>(w) * h, 0);
  ForwardClearanceChecker checker;
  checker.Configure(res, 0.55, 8.0);
  checker.SetFootprint(RectFootprint());
  ASSERT_TRUE(checker.pruning_available());
  ASSERT_NEAR(checker.circumradius(), std::hypot(0.394, 0.224), 1e-6);
  ASSERT_NEAR(checker.inscribed_radius(), 0.224, 1e-6);
  EXPECT_EQ(checker.perimeter_sample_count(), 100U);

  std::size_t checks = 0;
  const auto out = checker.Evaluate(map.data(), w, h, ox, oy, 0.2, 0.0, 0.0, 0.17, 0.0,
                                    0.65, &checks);
  const auto ref = ReferenceClearance(map, w, h, res, ox, oy, 0.2, 0.0, 0.0, 0.17, 0.0, 0.65,
                                      RectFootprint());
  EXPECT_FALSE(out.blocked);
  EXPECT_FALSE(ref.blocked);
  EXPECT_LT(checks * 100U, ref.checks);
  EXPECT_LE(checks, 13U);
}

TEST(ForwardClearanceCheckerTest, RebuildsPerimeterAfterResolutionChangeAndClearsInvalidFootprint) {
  ForwardClearanceChecker checker;
  checker.Configure(0.1, 0.8, 8.0);
  checker.SetFootprint(RectFootprint());
  const std::size_t coarse_samples = checker.perimeter_sample_count();
  checker.Configure(0.025, 0.8, 8.0);
  EXPECT_GT(checker.perimeter_sample_count(), coarse_samples);
  checker.SetFootprint({{0.1, 0.1}});
  EXPECT_FALSE(checker.pruning_available());
  EXPECT_DOUBLE_EQ(checker.circumradius(), 0.0);
}

TEST(ForwardClearanceCheckerTest, MatchesFineReferenceWithNoFalseNegatives) {
  const int w = 120, h = 120;
  const double res = 0.025, ox = -1.5, oy = -1.5;
  std::vector<uint8_t> map(static_cast<std::size_t>(w) * h, 0);
  SetWall(map, w, h, 70, 30, 72, 95);
  SetWall(map, w, h, 35, 55, 52, 57);
  SetWall(map, w, h, 90, 20, 91, 60);
  SetWall(map, w, h, 20, 90, 40, 91);
  InflateCosts(map, w, h, res, ox, oy);
  ForwardClearanceChecker checker;
  checker.Configure(res, 0.55, 8.0);
  checker.SetFootprint(RectFootprint());
  std::mt19937 rng(12345);
  std::uniform_real_distribution<double> px(-1.0, 1.0), py(-1.0, 1.0);
  std::uniform_real_distribution<double> yaw_d(-3.14159, 3.14159);
  std::uniform_real_distribution<double> vx_d(-0.25, 0.25), wz_d(-1.2, 1.2);
  int ref_blocked = 0;
  for (int i = 0; i < 1500; ++i) {
    const double x = px(rng), y = py(rng), yaw = yaw_d(rng);
    const double vx = vx_d(rng), wz = wz_d(rng);
    const double check_time = 0.65;
    const auto ref = ReferenceClearance(map, w, h, res, ox, oy, x, y, yaw, vx, wz, check_time,
                                        RectFootprint());
    const auto out = checker.Evaluate(map.data(), w, h, ox, oy, x, y, yaw, vx, wz, check_time);
    if (ref.blocked) {
      ++ref_blocked;
      ASSERT_TRUE(out.blocked) << "false negative at case " << i << " pose " << x << "," << y
                               << " yaw=" << yaw << " vx=" << vx << " wz=" << wz;
    }
    if (out.blocked) {
      EXPECT_EQ(out.speed_scale, 0.0);
    }
  }
  EXPECT_GT(ref_blocked, 50);
}

TEST(ForwardClearanceCheckerTest, DisabledPruningFallsBackToFullPerimeter) {
  const int w = 120, h = 120;
  const double res = 0.025, ox = -1.5, oy = -1.5;
  std::vector<uint8_t> map(static_cast<std::size_t>(w) * h, 0);
  SetWall(map, w, h, 95, 10, 97, 110);
  InflateCosts(map, w, h, res, ox, oy);
  ForwardClearanceChecker checker;
  checker.Configure(res, 0.30, 8.0);  // inflation smaller than circumradius + resolution
  checker.SetFootprint(RectFootprint());
  EXPECT_FALSE(checker.pruning_available());
  std::size_t checks = 0;
  const auto out = checker.Evaluate(map.data(), w, h, ox, oy, 0.0, 0.0, 0.0, 0.17, 0.0, 0.65,
                                    &checks);
  const auto ref = ReferenceClearance(map, w, h, res, ox, oy, 0.0, 0.0, 0.0, 0.17, 0.0, 0.65,
                                      RectFootprint());
  EXPECT_FALSE(out.blocked);
  EXPECT_FALSE(ref.blocked);
  EXPECT_GT(checks, 300U);
}

TEST(ForwardClearanceCheckerTest, DetectsThinWallAheadAndDuringSpin) {
  const int w = 100, h = 100;
  const double res = 0.025, ox = -1.25, oy = -1.25;
  std::vector<uint8_t> map(static_cast<std::size_t>(w) * h, 0);
  SetWall(map, w, h, 58, 0, 58, 99);  // one-cell-thick lethal wall ahead
  InflateCosts(map, w, h, res, ox, oy);
  ForwardClearanceChecker checker;
  checker.Configure(res, 0.55, 8.0);
  checker.SetFootprint(RectFootprint());
  // Moving straight at the wall must block once the footprint reaches it.
  bool blocked = false;
  for (double x = 0.0; x < 0.35; x += 0.02) {
    const auto out = checker.Evaluate(map.data(), w, h, ox, oy, x, 0.0, 0.0, 0.17, 0.0, 0.65);
    if (out.blocked) {
      blocked = true;
      break;
    }
  }
  EXPECT_TRUE(blocked);
  // In-place rotation sweep at fixed pose: compare every yaw against fine reference.
  for (int deg = 0; deg < 360; deg += 7) {
    const double yaw = deg * M_PI / 180.0;
    const auto ref = ReferenceClearance(map, w, h, res, ox, oy, 0.0, 0.0, yaw, 0.0, 1.0, 0.5,
                                        RectFootprint());
    const auto out = checker.Evaluate(map.data(), w, h, ox, oy, 0.0, 0.0, yaw, 0.0, 1.0, 0.5);
    if (ref.blocked) {
      ASSERT_TRUE(out.blocked) << "spin false negative at deg=" << deg;
    }
  }
}

}  // namespace
}  // namespace umeonigiri_autonomy
