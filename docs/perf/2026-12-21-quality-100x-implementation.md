# Quality-100x Implementation Record — 2026-12-21

## Confirmed from primary source (compiled & tested)

- **Protocol v2 (`0xA5 0x5A` + CRC-8/MAXIM + Seq, 4WS)**:
  - `firmware/main_board/include/meister_protocol.h`, `src/meister_protocol.cpp`
  - 4ch steering, gripper angle payload, heartbeat, servo health/steer angle feedback.
  - Unity: `firmware/main_board` native tests (62 cases PASS).
  - PC: integrated via `ros/src/umeonigiri_serial_bridge/src/stream_parser.cpp` + `frames.cpp`.
- **STS3235 burst telemetry**: `StsBus::readServoTelemetry()` reads SRAM 56..65 in one packet;
  Feedback emits 100 Hz state, 25 Hz `kFbSteerAngle`, and 25 Hz round-robin `kFbServoHealth`.
- **FOC safety primitives**:
  - `sl_power_profile.h`: BENCH_12V_6A / LIPO_3S_PROD with hard INA240 ceiling invariants.
  - `sl_safety_math.h`: `ThermalI2tGuard` (warn derating + trip latch).
  - `sl_drive.cpp`: profile UVLO/OVP thresholds, I²t derating/trip, MTPA toggle, binary telemetry fill.
  - `sl_state_machine.cpp`: climbing progress threshold 0.15 → 0.04 wheel rad/s.
  - Native Unity: 43 cases PASS (includes profile limits and I²t tests).
- **FOC binary protocol (`0xAA 0x55` + CRC-8/MAXIM)**: `sl_protocol.h/.cpp` shared by FW/PC;
  PC gtest `test_sl_protocol` 5 cases PASS. Firmware main loop accepts binary commands and
  emits `FB_DUAL_STATE` / `FB_FAULT_EVENT` at 100 Hz / 3× on fault.
- **Autonomy**:
  - `bench_metrics.py`, `benchmark_autonomy.py`, `replay_odom_bag.py`, `tools/run_autonomy_bench.sh`,
    `worlds/dynamic_obstacle.sdf` added. `--self-test` passes.
  - `ackermann_imu_odometry.hpp`: slope pitch projection, per-wheel 4WS residual outlier rejection,
    covariance scale 10.0, FOC timeout fallback. gtest: 19 cases PASS.
  - `exact_path_tracker_core.cpp`: STS3235 `max_steer_rate_rad_s` curvature-rate velocity cap.
  - `real_robot.launch.py`: `drive_profile:=foc_production|mainboard_only`, `foc_baud:=460800`.
- **Safety supervisor core**: `safety_supervisor.hpp/.cpp` with latch/clear/rollback; gtest added.
- **CI**: `tools/ci_quality_gate.sh` (`--fast` passes; full runs FW/ROS/tools/WebUI tests).

## Measured

- `umeonigiri_serial_bridge` colcon test: 12 gtest suites, 100% PASS (includes v2 protocol,
  SL protocol, safety supervisor, odometry).
- `firmware/main_board` native: 62 tests PASS.
- `firmware/foc_sensorless` native: 43 tests PASS.
- `benchmark_autonomy.py --self-test` and `replay_odom_bag.py --self-test` PASS.
- `tools/gen_config.py --check` PASS.

## Needs hardware confirmation (`★要確認★`)

- FEETECH STS3235 `Present Speed` / `Present Load` sign-bit interpretation (implemented per plan
  assumption, marked in code).
- `MSTE_BUS_RESP_TIMEOUT_US` / inter-frame gap on the 8-servo daisy chain.
- STS3235 loaded steering rate (default `2.2 rad/s`) and alignment tolerance.
- M5Stack Tab5 IMU yaw CCW sign.
- I²t constants (`I_cont`, `tau_cool`, `E_warn`, `E_trip`) with thermal camera.
- Plan A 2ch loopFOC frequency ≥ 3 kHz, 460800 bps 10-minute CRC error budget, 7–10 rps MTPA
  efficiency and FOC bench gates M7–M15/S-I2T.

## Not yet verified (`✗ Unverified`)

- Full ESP32 firmware link/upload in this environment (`esptool` binary missing at
  `/home/so/.platformio/penv/bin/esptool`; all C++ sources compiled before link).
- Full Gazebo/ROS benchmark scenarios S1–S4 on real/RK3588 hardware.
- Physical full-system E-STOP latency ≤ 50 ms and fault-injection FI-1..FI-4.
- Vision/Arm large-file splits (T4.2/T4.3) were not performed in this pass; no functional
  change claimed there.
