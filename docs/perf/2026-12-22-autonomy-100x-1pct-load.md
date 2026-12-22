# Autonomy 100x Precision / 1/100 Load — Implementation Report (2026-12-22)

> Baseline commit: `e52b468` (code at plan start; measured on `origin/main` before slice 2).
> Slice branches: `feat/autonomy-bench-v2`, `feat/autonomy-load-hotpaths`,
> `feat/autonomy-r1-split-odom`, `feat/autonomy-precision-ctrl`, `feat/autonomy-load-arch`.
> Verdict vocabulary follows AGENTS.md §7 (R10).

## 1. Phase 0 Baseline Artifacts (Measured)

| File | Contents |
|---|---|
| `docs/perf/logs/baseline_e52b468_hotpaths.json` | Tracker / forward clearance / planner microbench |
| `docs/perf/logs/baseline_e52b468_lidar.json` | Scan processor microbench (500 pts x 1000 scans) |
| `docs/perf/logs/baseline_e52b468_autonomy.json` | S1–S4 headless Gazebo benchmark (`MEISTER_GL=hardware`) |

Hardware/host notes: x86_64 host with NVIDIA GTX 1050 Ti; `MEISTER_GL=hardware` required because the
hardware GL crash reproduced under forced llvmpipe on this host (Panfrost workaround still applies on
Mali-G610 machines). S4 mapping scenario terminated immediately in baseline due to the existing
mapping-state wait logic; recorded as-is (baseline, not a pass).

## 2. Before / After Microbenchmarks (Measured)

### 2.1 `bench_autonomy_hotpaths` (10,000 iterations, Release, `-O3`)

| Metric | Baseline e52b468 | After (slice 2) | Ratio |
|---|---:|---:|---:|
| Tracker `ComputeVelocity` P50 | 0.479 µs | 0.301 µs | 1.59× faster |
| Tracker P99 | 0.630 µs | 0.547 µs | 1.15× |
| Tracker allocs/tick | 0 | 0 | — |
| Clearance free-space P50 | 10.643 µs | 0.108 µs | 98.5× faster |
| Clearance free-space checks/s @50 Hz | 65,700 | 650 | **101× reduction** |
| Clearance near-obstacle P50 | 10.628 µs | 0.109 µs | 97.5× |
| Clearance narrow-corridor P50 | 10.630 µs | 0.109 µs | 97.5× |
| Planner 200×200 | 0.2218 ms (8 exp) | 0.2064 ms (8 exp) | 1.07× |
| Planner 400×400 | 0.7285 ms (8 exp) | 0.7137 ms (8 exp) | 1.02× |
| Planner 800×800 | 2.8391 ms (8 exp) | 2.7260 ms (8 exp) | 1.04× |

Clearance maps after slice 2 include Nav2 inflation-cost decay so the circumradius-cost early-prune
path is exercised (free / 0.276 m lateral clearance / narrow corridor). Conservative fallback keeps
full perimeter checks when `inflation_radius <= circumradius + resolution` or no inflation layer exists.

### 2.2 `bench_scan_processor` (500 points/scan × 1,000 scans)

| Metric | Baseline e52b468 | After (slice 2) | Ratio |
|---|---:|---:|---:|
| P50 µs/scan | 44.444 | 24.450 | 1.82× faster |
| P95 µs/scan | 53.679 | 34.002 | 1.58× |
| P99 µs/scan | 57.592 | 37.552 | 1.53× |
| Dynamic allocations/scan | 0 | 0 | — |

KPI `< 150 µs/scan` was already met at baseline; after slice 2 it is 24.45 µs/scan.
The `1/10` load target was not reached by this microbenchmark alone (measured 1.82×); the D500 node
also uses the slice-3 continuous-time motion-history deskew and subscriber-zero skip.

### 2.3 Sim S1–S4

Baseline (`baseline_e52b468_autonomy.json`, Measured):
- S1: `cte_p95=15.49 mm`, `cte_max=52.61 mm`, `goal_xy=1.27 mm`, `goal_yaw=11.86 mrad`, `collision=0`, `mission=74.5 s` (FAIL old CTE limit)
- S2: `cte_p95=228.4 mm`, `cte_max=608.7 mm`, `goal_xy=5.16 mm`, `goal_yaw=12.44 mrad`, `mission=105.8 s`
- S3: PASS under existing thresholds; `goal_xy=12.76 m` (not a meaningful goal case)
- S4: terminated immediately (`0.0008 s`) — metric extraction issue in baseline harness

After slice 2 smoke S1 (Measured, intermediate): `cte_p95=15.58 mm`, `goal_xy=3.43 mm`,
`goal_yaw=11.27 mrad`, `mission=68.8 s`, `collision=0` — no precision regression from the
clearance/LiDAR hot-path changes.

After slice 5 full S1–S4 re-measurement: **★要確認★** — the post-slice-4 tightened goal tolerances
(2 mm / 4 mrad in sim yaml) can let goals hit the 180 s per-goal timeout, so a completed after-run
could not be captured in this session. Do not claim post-slice-5 S1–S4 KPI pass until re-run.

## 3. Slice Implementation Summary

1. **Slice 1 (`feat/autonomy-bench-v2`)**: Phase 0 harness, baseline JSONs, `profile_autonomy_stack.py`,
   `bench_metrics.py` extensions (`cte_rms_m`, `cte_p99_m`, `replan_count`, `cpu_per_node`, diff table).
2. **Slice 2 (`feat/autonomy-load-hotpaths`)**:
   - `ForwardClearanceChecker` with circumradius-cost pruning, precomputed perimeter samples, trig
     recurrence, resolution-adaptive steps, inflation-layer lookup (no duplicate yaml constants).
   - D500 Cartesian point transform + 0.1° cos/sin LUT with linear interpolation + subscriber-zero skip.
   - FeedbackPublisher subscriber gating; OdometryPublisher idle throttling (`idle_odom_rate_hz`).
3. **Slice 3 (`feat/autonomy-r1-split-odom`)**:
   - 4WS actual steering-angle 6-wheel WLS odometry, anisotropic rotated pose covariance, degraded flags
     + 2 Hz `/diagnostics`; `/esp32/steer_angles` subscription; launch test for `foc_production`.
   - Continuous-time 16-segment motion-history deskew table + `serial_latency_ms` stamp compensation.
   - R1 splits: planner (grid utils / JPS / G2 fillet / postprocess / core), tracker
     (velocity profile / kinematics guard / steer gate / config sanitize / core), d500
     (serial transport / sensor sync / config / motion history), odometry headers (types / slip /
     WLS / IMU fusion). All new/split source files ≤ 350 lines (most ≤ 300).
   - `half_l` R2 fix → `TrackerConfig::wheelbase_m` with ROS parameter exposure.
4. **Slice 4 (`feat/autonomy-precision-ctrl`)**:
   - Curvature-adaptive planner resampling (straight 0.05 m / fillet 0.005 m for fine config) and
     Savitzky-Golay 5-point curvature & `dk/ds`; steer-lag Smith predictor; `/esp32/steer_angles`
     alignment gate; bidirectional terminal micro-reverse; 3-stage clearance scaling + lateral bias;
     `inf_is_valid: true`; duplicate BT XML unified to `bt_lowspeed_replan.xml`.
   - Tests: `test_forward_clearance_checker` (4), `test_precision_ctrl` (2), scan deskew tests (2).
5. **Slice 5 (`feat/autonomy-load-arch`)**:
   - `real_robot.launch.py` 3 containers: `nav_rt_container` (CPU 4–6, thread_num 3),
     `io_bridge_container` (CPU 0–2, thread_num 3), `aux_ui_container` (CPU 3, thread_num 2),
     Vision prefix CPU 7. `behavior_server::BehaviorServer` confirmed composable in Jazzy via
     `ros2 component types` on this host (Measured on host ROS; RK3588 node-level ★要確認★).
   - `use_smoother_path:=false` default remaps controller `cmd_vel` directly to `/cmd_vel`.
   - Costmap / AMCL / SLAM localization reductions in `real_nav2_params.yaml`,
     `mapping_nav_params.yaml`, `real_mapper_params_localization.yaml`; `inf_is_valid: true`.
6. **Slice 6**: this report + index update.

## 4. Test / Gate Results (Measured)

- `colcon test --packages-select umeonigiri_autonomy umeonigiri_lidar umeonigiri_serial_bridge`:
  **276 tests, 0 errors, 0 failures, 0 skipped** (slice 5 tree).
- `./tools/ci_quality_gate.sh --fast`: **PASS** (config check, mojibake scan, large-file guard).
- Full `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`: **PASS** (7 packages).

## 5. R10 Status

- **Confirmed from primary source**: `behavior_server::BehaviorServer` composable plugin exists in
  `/opt/ros/jazzy` (`ros2 component types`); planner/tracker/d500 line splits verified by `wc -l`;
  baseline JSON values recorded from executed binaries; 276 gtest/pytest pass.
- **Measured**: microbenchmark before/after table §2.1–2.2; baseline S1–S4 §2.3; intermediate S1 smoke
  after slice 2; `MEISTER_GL=hardware` requirement on this host.
- **Needs confirmation (`★要確認★`)**:
  - S1–S4 after slice 5 (tightened tolerances / coarse global costmap / bidir terminal) full run.
  - RK3588 real-machine CPU, context switches, idle < 1 % (H1) with `profile_autonomy_stack.py`.
  - STS3235 loaded steering time constant / rate / alignment tolerance (H3) and real yaw sign (H4).
  - LD-D500 `serial_latency_ms=3.0 ms` calibration (H5) and real 6W odometry drift (H6).
  - Real goal stop accuracy / hunting (H7).
  - CycloneDDS/FastDDS SHM tuning between the 3 containers.
- **✗ Unverified**: hardware arm integration (unchanged from AGENTS.md); S3 dynamic obstacle
  `min_obstacle_dist`, S4 explore metrics remain harness-limited.
