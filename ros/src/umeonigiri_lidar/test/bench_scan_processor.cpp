// SPDX-License-Identifier: MIT
// Phase 0 microbenchmark for d500 scan processing: Tilt + SE(2) Deskew + Speckle.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <new>
#include <sstream>
#include <string>
#include <vector>

#include "umeonigiri_lidar/d500_protocol.hpp"
#include "umeonigiri_lidar/scan_processor.hpp"

namespace {
std::atomic<std::size_t> g_allocs{0};
thread_local bool g_count_allocs = false;
}  // namespace

void* operator new(std::size_t n) {
  if (g_count_allocs) g_allocs.fetch_add(1, std::memory_order_relaxed);
  void* p = std::malloc(n ? n : 1);
  if (!p) throw std::bad_alloc();
  return p;
}
void* operator new[](std::size_t n) { return ::operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace umeonigiri_lidar {
namespace {

using Clock = std::chrono::steady_clock;
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;

struct SimPoint {
  double angle_deg;
  double fraction;
  uint16_t distance_mm;
  uint8_t intensity;
};

struct ScanOutput {
  std::vector<float> ranges;
  std::vector<float> intensities;
};

// Mirrors D500Node::addPoint() + scan publish speckle pass at baseline e52b468.
void ProcessScan(const ScanFilterConfig& cfg, int bins, bool clockwise, double angle_offset_deg,
                 double range_min, double range_max, const TiltTransform& tilt, bool apply_tilt,
                 double scan_time_s, double vx, double vy, double wz,
                 const std::vector<SimPoint>& points, std::vector<float>& ranges,
                 std::vector<float>& intensities, std::vector<float>& scratch) {
  const float inf = std::numeric_limits<float>::infinity();
  std::fill(ranges.begin(), ranges.end(), inf);
  std::fill(intensities.begin(), intensities.end(), 0.0f);
  for (const auto& pt : points) {
    if (cfg.min_intensity > 0 && static_cast<int>(pt.intensity) < cfg.min_intensity) continue;
    double angle_deg = clockwise ? (360.0 - pt.angle_deg) : pt.angle_deg;
    double final_deg = angle_deg + angle_offset_deg;
    double range_m = static_cast<double>(pt.distance_mm) * 0.001;
    if (apply_tilt) {
      const double beam_rad = final_deg * kDegToRad;
      double corr_rad = 0.0;
      double corr_range = 0.0;
      tilt.ProjectFullCosSin(range_m, std::cos(beam_rad), std::sin(beam_rad),
                             corr_rad, corr_range);
      if (!std::isfinite(corr_range)) continue;
      final_deg = corr_rad * kRadToDeg;
      range_m = corr_range;
    }
    if (cfg.deskew_enabled) {
      const auto deskewed = DeskewPointSE2(
          range_m, final_deg * kDegToRad, pt.fraction, scan_time_s, vx, wz,
          cfg.deskew_min_vx_mps, cfg.deskew_min_wz_rad_s, cfg.deskew_sign, vy);
      final_deg = deskewed.angle_rad * kRadToDeg;
      range_m = deskewed.range_m;
    }
    if (!std::isfinite(range_m) || !std::isfinite(final_deg) ||
        range_m < range_min || range_m > range_max) {
      continue;
    }
    const int index = ComputeScanBinIndex(final_deg, bins);
    if (index < 0) continue;
    if (!std::isfinite(ranges[static_cast<std::size_t>(index)]) ||
        range_m < ranges[static_cast<std::size_t>(index)]) {
      ranges[static_cast<std::size_t>(index)] = static_cast<float>(range_m);
      intensities[static_cast<std::size_t>(index)] = static_cast<float>(pt.intensity);
    }
  }
  if (cfg.speckle_filter_enabled) {
    ApplySpeckleFilter(ranges, cfg.speckle_max_neighbor_diff_m, scratch);
    for (std::size_t i = 0; i < ranges.size(); ++i) {
      if (!std::isfinite(ranges[i])) intensities[i] = 0.0f;
    }
  }
}

struct LidarBench {
  int iterations{0};
  int points_per_scan{0};
  double p50_us{0.0}, p95_us{0.0}, p99_us{0.0}, mean_us{0.0};
  double allocs_per_scan{0.0};
  std::size_t speckle_removed{0};
};

LidarBench RunBench(int iterations, int points_per_scan) {
  ScanFilterConfig cfg;
  cfg.speckle_filter_enabled = true;
  cfg.speckle_max_neighbor_diff_m = 0.25f;
  cfg.deskew_enabled = true;
  cfg.deskew_min_wz_rad_s = 0.05;
  cfg.deskew_min_vx_mps = 0.02;
  cfg.deskew_sign = 1.0;
  cfg.min_intensity = 15;
  cfg.tilt_compensation_enabled = true;
  const int bins = 720;
  const double scan_time_s = ComputeScanTimeSec(0, 10.0);
  const TiltTransform tilt = TiltTransform::FromRollPitch(0.02, 0.03, 0.25);
  std::vector<SimPoint> points;
  points.reserve(static_cast<std::size_t>(points_per_scan));
  for (int i = 0; i < points_per_scan; ++i) {
    const double angle = static_cast<double>(i) * 360.0 / static_cast<double>(points_per_scan);
    const double range = 2.0 + 0.4 * std::sin(angle * kDegToRad * 6.0);
    points.push_back({angle, angle / 360.0,
                      static_cast<uint16_t>(range * 1000.0), 120});
  }
  std::vector<float> ranges(static_cast<std::size_t>(bins),
                            std::numeric_limits<float>::infinity());
  std::vector<float> intensities(static_cast<std::size_t>(bins), 0.0f);
  std::vector<float> scratch(static_cast<std::size_t>(bins), 0.0f);
  std::vector<double> samples;
  samples.reserve(static_cast<std::size_t>(iterations));
  std::size_t allocs = 0;
  std::size_t removed = 0;
  for (int i = 0; i < iterations; ++i) {
    g_allocs.store(0, std::memory_order_relaxed);
    g_count_allocs = true;
    const auto t0 = Clock::now();
    ProcessScan(cfg, bins, true, 0.0, 0.12, 12.0, tilt, true, scan_time_s, 0.17, 0.0, 0.4,
                points, ranges, intensities, scratch);
    const double elapsed =
        std::chrono::duration<double, std::micro>(Clock::now() - t0).count();
    g_count_allocs = false;
    allocs += g_allocs.load(std::memory_order_relaxed);
    samples.push_back(elapsed);
    for (float r : ranges) {
      if (!std::isfinite(r)) ++removed;
    }
  }
  std::sort(samples.begin(), samples.end());
  auto at = [&](double q) {
    return samples[static_cast<std::size_t>(
        std::llround(q * static_cast<double>(samples.size() - 1)))];
  };
  LidarBench out;
  out.iterations = iterations;
  out.points_per_scan = points_per_scan;
  out.p50_us = at(0.50);
  out.p95_us = at(0.95);
  out.p99_us = at(0.99);
  double sum = 0.0;
  for (double s : samples) sum += s;
  out.mean_us = sum / static_cast<double>(samples.size());
  out.allocs_per_scan = static_cast<double>(allocs) / static_cast<double>(iterations);
  out.speckle_removed = removed;
  return out;
}

std::string ToJson(const std::string& label, const LidarBench& b) {
  std::ostringstream os;
  os << std::setprecision(9) << "{\n  \"label\": \"" << label << "\",\n"
     << "  \"benchmarks\": {\n    \"scan_processor\": {\n"
     << "      \"iterations\": " << b.iterations << ",\n"
     << "      \"points_per_scan\": " << b.points_per_scan << ",\n"
     << "      \"p50_us\": " << b.p50_us << ",\n"
     << "      \"p95_us\": " << b.p95_us << ",\n"
     << "      \"p99_us\": " << b.p99_us << ",\n"
     << "      \"mean_us\": " << b.mean_us << ",\n"
     << "      \"allocs_per_scan\": " << b.allocs_per_scan << "\n"
     << "    }\n  }\n}\n";
  return os.str();
}

}  // namespace
}  // namespace umeonigiri_lidar

int main(int argc, char** argv) {
  using namespace umeonigiri_lidar;
  int iterations = 1000;
  int points_per_scan = 500;
  std::string json_path;
  std::string label = "unknown";
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--json" && i + 1 < argc) {
      json_path = argv[++i];
    } else if (arg == "--iterations" && i + 1 < argc) {
      iterations = std::max(1, std::atoi(argv[++i]));
    } else if (arg == "--points" && i + 1 < argc) {
      points_per_scan = std::max(1, std::atoi(argv[++i]));
    } else if (arg == "--label" && i + 1 < argc) {
      label = argv[++i];
    }
  }
  const LidarBench bench = RunBench(iterations, points_per_scan);
  std::cout << std::fixed << std::setprecision(3)
            << "scan p50=" << bench.p50_us << "us p95=" << bench.p95_us
            << "us p99=" << bench.p99_us << "us mean=" << bench.mean_us
            << "us allocs/scan=" << bench.allocs_per_scan
            << " points=" << bench.points_per_scan << "\n";
  if (!json_path.empty()) {
    std::ofstream f(json_path);
    if (!f) {
      std::cerr << "cannot write " << json_path << "\n";
      return 2;
    }
    f << ToJson(label, bench);
  }
  return 0;
}
