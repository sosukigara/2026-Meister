// SPDX-License-Identifier: MIT
// Phase 0 microbenchmark for autonomy hot paths: tracker tick, forward clearance, planner.
#include <atomic>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "bench_hotpaths_impl.hpp"

namespace umeonigiri_autonomy {
namespace bench {
std::atomic<std::size_t> g_allocs{0};
thread_local bool g_count_allocs = false;
}  // namespace bench
}  // namespace umeonigiri_autonomy

void* operator new(std::size_t n) {
  if (umeonigiri_autonomy::bench::g_count_allocs) {
    umeonigiri_autonomy::bench::g_allocs.fetch_add(1, std::memory_order_relaxed);
  }
  void* p = std::malloc(n ? n : 1);
  if (!p) throw std::bad_alloc();
  return p;
}
void* operator new[](std::size_t n) { return ::operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace umeonigiri_autonomy {
namespace bench {

std::string JsonNumber(double v) {
  std::ostringstream os;
  os << std::setprecision(9) << v;
  return os.str();
}

std::string ToJson(const std::string& label, int iterations, const TrackerBench& tracker,
                   const std::vector<ClearanceBench>& clearance,
                   const std::vector<PlannerBench>& planners) {
  std::ostringstream os;
  os << "{\n  \"label\": \"" << label << "\",\n  \"iterations\": " << iterations
     << ",\n  \"benchmarks\": {\n";
  os << "    \"tracker_compute_velocity\": {\"p50_us\": " << JsonNumber(tracker.us.p50)
     << ", \"p95_us\": " << JsonNumber(tracker.us.p95)
     << ", \"p99_us\": " << JsonNumber(tracker.us.p99)
     << ", \"mean_us\": " << JsonNumber(tracker.us.mean)
     << ", \"allocs_per_tick\": " << JsonNumber(tracker.allocs_per_tick) << "},\n";
  os << "    \"forward_clearance\": {\n";
  for (std::size_t i = 0; i < clearance.size(); ++i) {
    const auto& c = clearance[i];
    static const char* kNames[] = {"free_space", "near_obstacle", "narrow_corridor"};
    os << "      \"" << kNames[i] << "\": {\"p50_us\": " << JsonNumber(c.us.p50)
       << ", \"p99_us\": " << JsonNumber(c.us.p99)
       << ", \"cell_checks_per_tick\": " << JsonNumber(c.cell_checks_per_tick)
       << ", \"cell_checks_per_sec_50hz\": "
       << JsonNumber(c.cell_checks_per_sec_50hz)
       << ", \"blocked\": " << (c.blocked ? "true" : "false") << "}"
       << (i + 1 < clearance.size() ? ",\n" : "\n");
  }
  os << "    },\n    \"planner\": [\n";
  for (std::size_t i = 0; i < planners.size(); ++i) {
    const auto& p = planners[i];
    os << "      {\"grid\": \"" << p.grid << "\", \"ms\": " << JsonNumber(p.ms)
       << ", \"expanded_nodes\": " << p.expanded_nodes
       << ", \"success\": " << (p.success ? "true" : "false")
       << ", \"poses\": " << p.poses
       << ", \"path_length_m\": " << JsonNumber(p.path_length_m) << "}"
       << (i + 1 < planners.size() ? ",\n" : "\n");
  }
  os << "    ]\n  }\n}\n";
  return os.str();
}

}  // namespace bench
}  // namespace umeonigiri_autonomy

int main(int argc, char** argv) {
  using namespace umeonigiri_autonomy;
  using namespace umeonigiri_autonomy::bench;
  int iterations = 10000;
  int planner_repeats = 3;
  std::string json_path;
  std::string label = "unknown";
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--json" && i + 1 < argc) {
      json_path = argv[++i];
    } else if (arg == "--iterations" && i + 1 < argc) {
      iterations = std::max(1, std::atoi(argv[++i]));
    } else if (arg == "--planner-repeats" && i + 1 < argc) {
      planner_repeats = std::max(1, std::atoi(argv[++i]));
    } else if (arg == "--label" && i + 1 < argc) {
      label = argv[++i];
    }
  }
  const TrackerBench tracker = BenchTracker(iterations);
  std::vector<ClearanceBench> clearance;
  clearance.push_back(BenchClearance("free_space", iterations));
  clearance.push_back(BenchClearance("near_obstacle", iterations));
  clearance.push_back(BenchClearance("narrow_corridor", iterations));
  std::vector<PlannerBench> planners;
  for (int edge : {200, 400, 800}) {
    planners.push_back(BenchPlanner(edge, planner_repeats));
  }

  std::cout << std::fixed << std::setprecision(3);
  std::cout << "tracker  p50=" << tracker.us.p50 << "us p95=" << tracker.us.p95
            << "us p99=" << tracker.us.p99 << "us allocs/tick=" << tracker.allocs_per_tick
            << "\n";
  static const char* kNames[] = {"free_space", "near_obstacle", "narrow_corridor"};
  for (std::size_t i = 0; i < clearance.size(); ++i) {
    const auto& c = clearance[i];
    std::cout << "clearance[" << kNames[i] << "] p50=" << c.us.p50 << "us p99=" << c.us.p99
              << "us checks/tick=" << c.cell_checks_per_tick
              << " checks/s@50Hz=" << c.cell_checks_per_sec_50hz
              << " blocked=" << (c.blocked ? "yes" : "no") << "\n";
  }
  for (const auto& p : planners) {
    std::cout << "planner[" << p.grid << "] ms=" << p.ms << " expanded=" << p.expanded_nodes
              << " success=" << (p.success ? "yes" : "no") << " poses=" << p.poses << "\n";
  }
  if (!json_path.empty()) {
    std::ofstream f(json_path);
    if (!f) {
      std::cerr << "cannot write " << json_path << "\n";
      return 2;
    }
    f << ToJson(label, iterations, tracker, clearance, planners);
  }
  return 0;
}
