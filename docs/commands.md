# Execution, Test, and Verification Commands — Meister

> Run `pio` commands with `firmware/main_board/` as cwd. Run `ros2` commands with `ros/` as cwd (R6). For detailed pitfalls, see [docs/pitfalls.md](pitfalls.md).

**目次**

| 基本・ビルド・設定 (1–8) | 検証・運用・ベンチ (9–18) |
|---|---|
| [1. Prerequisites](#1-prerequisites) | [9. Vision A/B Testing (Comparing Models on Identical Input)](#9-vision-ab-testing-comparing-models-on-identical-input) |
| [2. Build](#2-build) | [10. Profiling Vision Breakdown](#10-profiling-vision-breakdown) |
| [3. Tests](#3-tests) | [11. Viewing Vision Output in RViz](#11-viewing-vision-output-in-rviz) |
| [4. Hardware Verification (`comm_check`)](#4-hardware-verification-comm_check) | [12. Switching Vision Backends](#12-switching-vision-backends) |
| [5. Launch](#5-launch) | [13. Changing ROS Parameters from the Web UI](#13-changing-ros-parameters-from-the-web-ui) |
| [5.5 Measuring CPU Breakdown](#55-measuring-cpu-breakdown) | [14. Eye-in-Hand Camera + NPU Detection + SLAM (Headless)](#14-eye-in-hand-camera--npu-detection--slam-headless) |
| [6. Firmware Build Variants (Conditional Compilation Check)](#6-firmware-build-variants-conditional-compilation-check) | [15. Controller Teleop (Web UI)](#15-controller-teleop-web-ui) |
| [6.5 Worktree Workflow and Landing Changes (R13)](#65-worktree-workflow-and-landing-changes-r13) | [16. Integrated Quality Gate](#16-integrated-quality-gate) |
| [7. Automated Checks](#7-automated-checks) | [17. Autonomy Benchmark & Odometry Replay](#17-autonomy-benchmark--odometry-replay) |
| [8. Checklist for Configuration Changes](#8-checklist-for-configuration-changes) | [18. Servo Bus Bench (Waveshare 25514, direct PC control)](#18-servo-bus-bench-waveshare-25514-direct-pc-control) |

## 1. Prerequisites

- PlatformIO CLI (`pio`) available.
- ROS 2 Jazzy sourced.
- `libserial-dev` installed (detected via `pkg_check_modules`).
- When hardware is connected, `upload_port` / `monitor_port` are pinned by-id in `platformio.ini` to prevent flashing the wrong board.

## 2. Build

```bash
# Full build (8 packages in parallel)
./build

# Tests are only built when BUILD_TESTING=ON (./build defaults to OFF for speed)
BUILD_TESTING=ON ./build

# Firmware (all three envs the CI gate builds)
cd firmware/main_board
pio run -e esp32dev -e esp32dev_usbuart -e esp32s3dev_usbuart

# Build with debug flags as well so conditional compilation branches do not break silently
PLATFORMIO_BUILD_FLAGS="-DMSTE_SERVO_DRIVER_DEBUG=1" pio run -e esp32dev

# Flash (cwd: firmware/main_board)
pio run -e esp32dev -t upload
```

## 3. Tests

```bash
# Firmware protocol / bus codec / kinematics (Unity, 65 cases)
cd firmware/main_board && pio test -e native && cd ../..

# ROS 2 C++ tests. Build them first: ./build defaults to BUILD_TESTING=OFF, so
# `colcon test` alone runs 0 tests. Enable tests, then run them (run from repo root).
BUILD_TESTING=ON ./build
cd ros && colcon test --packages-select umeonigiri_serial_bridge   # single package
colcon test && colcon test-result --verbose                        # every package with tests
cd ..

# Python bench tools and WebUI Node tests (also run by tools/ci_quality_gate.sh, from repo root)
pytest tools/tests
node --test ros/src/umeonigiri_webnav/test/test_webui_unit.mjs \
  ros/src/umeonigiri_webnav/test/test_nlu_eval.mjs
```

Per-package ROS 2 test suites (`colcon test` covers all of them): `umeonigiri_serial_bridge`, `umeonigiri_vision`, `umeonigiri_webnav`, `umeonigiri_autonomy`, `umeonigiri_lidar`, `umeonigiri_moveit_config`. Firmware `pio test -e native` also exists for `foc_rover/`, `foc_sensorless/`, and `m5stack_imu/` (run from each project directory).

## 4. Hardware Verification (`comm_check`)

Do not commit until hardware `comm_check` passes all 3 steps.

```bash
# Repository root
ros2 run umeonigiri_serial_bridge umeonigiri_comm_check --port /dev/ttyUSB0
# Steps: uplink / downlink / err_flag

# Measure FB_STATE rate
ros2 run umeonigiri_serial_bridge umeonigiri_hz_measure --port /dev/ttyUSB0 --expect-hz 100
```

## 5. Launch

```bash
# Hardware wiring mode (default; no Gazebo; requires LD-D500 + ESP32)
./launch
# Simulation mode (with Gazebo)
./launch --sim [grasp_arena|warehouse|maze|empty|stairs]
# Virtual arm + Gazebo GUI + MoveIt 2 + RViz + vision (one command)
./scripts/launch_arm_gasp.sh [--world grasp] [--detector vision|yolo|yolo_strict|auto] [--no-gz-gui] [--no-rviz] [--bag|--no-bag] [--bag-dir <dir>]
# Standalone vision (camera + detector, no Nav2/Gazebo)
./scripts/launch_vision.sh
# Stop
./kill.sh
```

- `scripts/launch_arm_gasp.sh` wraps `umeonigiri_moveit_config/auto_grasp.launch.py` with `mode:=sim`, `world:=grasp`, `detector:=vision`, `gz_gui:=true`, and `use_rviz:=true` (flags: `--detector`, `--no-gz-gui`, `--no-rviz`, `--bag`/`--no-bag`, `--bag-dir`). It drives the virtual arm only; the physical arm and grasping are still unimplemented.
- Prerequisites: MoveIt 2 (`sudo apt install -y ros-jazzy-moveit ros-jazzy-moveit-configs-utils`) and `./build`, which now builds `umeonigiri_moveit_config` too.
- `./launch --sim` selects the GL default as follows: **x86_64** defaults to `hardware`; **aarch64/arm64** defaults to **`software` (`llvmpipe`)** because Panfrost GL 3.3 breaks Ogre2 rendering/LiDAR (pitfalls P13). Override with `MEISTER_GL=hardware` on hardware whose GL stack is capable (or `MEISTER_GL=software` to force software on x86_64). When `software` is selected, Gazebo GUI and RViz default to off (opt in with `MEISTER_GUI=1` / `MEISTER_RVIZ=1`); hardware GL keeps both on by default.
- Hardware mode launches `umeonigiri_autonomy/real_robot.launch.py` (`robot_state_publisher` + LD-D500 + SLAM + Nav2 + `serial_bridge` + Web UI + vision).
- Ports can be overridden via environment variables (defaults: ESP32 `/dev/ttyUSB0`, LD-D500 `/dev/ttyUSB1`; leaving both on `ttyUSB0` causes a conflict). `by-id` / `by-path` is recommended.
  ```bash
  MEISTER_SERIAL_PORT=/dev/ttyUSB0 MEISTER_LIDAR_PORT=/dev/ttyUSB1 ./launch
  # Legacy aliases MEISTAR_SERIAL_PORT / MEISTAR_LIDAR_PORT are still accepted as fallback.
  ```
- Without serial permissions, neither `/scan` nor `/esp32/state` will publish. If `dialout` is missing from `groups`, run `sudo usermod -a -G dialout $USER` and log back in.
- `launch` sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (replacing deprecated `ROS_LOCALHOST_ONLY=1`) to avoid VPN multicast issues, but **only for child processes**; separate terminal `ros2` CLI sessions do not inherit it.
- Display components default to off under software GL (the aarch64 default); opt in with `MEISTER_GUI=1` / `MEISTER_RVIZ=1`. Hardware GL keeps both on by default. To disable explicitly:
  ```bash
  MEISTER_GUI=0 MEISTER_RVIZ=0 ./launch --sim maze
  ```
  On Orange Pi 5 Max (2026-12-29 実測), disabling GUI/RViz lowers system CPU from 691% to 409% while RTF stays 0.49–0.65. View the map and pose in the Web UI. Sensors (`/scan`, `/camera/image_raw`) still run server-side in headless mode.
- On machines where Mali/Panfrost only exposes GL 3.3 (e.g. Orange Pi 5 Max), Ogre2 shaders fail, camera images are corrupted, and Gazebo's LiDAR reads a constant short range (measured ~0.36–0.47 m on the robot self-ring). aarch64 therefore selects `software` by default; hardware GL is opt-in via `MEISTER_GL=hardware`. See [pitfalls P13](pitfalls.md).
- Sensor load is selected via `MEISTER_SIM_PROFILE`. Simulation defaults to `lite`.
  ```bash
  MEISTER_SIM_PROFILE=full ./launch --sim maze   # 640 pts/10 Hz, 640x480/10 Hz
  ```
  `lite` uses 360 pts/5 Hz and 320x240/5 Hz. Under software rendering, `lite` is required to approach real-time (measured RTF 0.89 in `maze`). `warehouse` has heavy external meshes (~0.2 RTF), so **use `maze` for algorithm validation**.
- The arm (eye-in-hand) camera resolution/rate also follow `MEISTER_SIM_PROFILE`: `lite` defaults to **320x240 @ 4 Hz**, `full` to **640x360 @ 10 Hz**. Override each value explicitly with `MEISTER_ARM_CAMERA_WIDTH`, `MEISTER_ARM_CAMERA_HEIGHT`, or `MEISTER_ARM_CAMERA_RATE` (explicit env wins over the profile):
  ```bash
  MEISTER_ARM_CAMERA_WIDTH=640 MEISTER_ARM_CAMERA_HEIGHT=360 MEISTER_ARM_CAMERA_RATE=6 ./launch --sim
  ```
  The lite default applies on all architectures. With `MEISTER_ECO=1`, `MEISTER_SIM_PROFILE` still defaults to `lite`; an explicit `MEISTER_SIM_PROFILE=full` uses the full 640x360@10 (the old ECO-only 6 Hz override was removed).

## 5.5 Measuring CPU Breakdown

```bash
# While running, integrate per-process CPU over a 20-second window
# using utime+stime deltas from /proc/<pid>/stat (top's instantaneous values fluctuate wildly).
for p in $(pgrep -f 'ros2|gz sim'); do
  awk '{print $2, $14+$15}' /proc/$p/stat
done   # Run again after 20 seconds and convert delta to 1 core = 100%
```

**Do not extrapolate simulation CPU figures to hardware estimates.** `gz` publishes `/clock` on every step, inflating each Nav2 node's CPU cost proportionally to message volume (hardware has no `/clock`).

## 6. Firmware Build Variants (Conditional Compilation Check)

1. `pio run -e esp32dev`
2. `pio run -e esp32dev_usbuart`
3. `pio run -e esp32s3dev_usbuart`
4. `PLATFORMIO_BUILD_FLAGS="-DMSTE_SERVO_DRIVER_DEBUG=1" pio run -e esp32dev`
5. `pio test -e native`

## 6.5 Worktree Workflow and Landing Changes (R13)

```bash
# From main checkout (/home/so/Meister): start
git fetch origin
git worktree add -b <type>/<topic> .worktrees/<topic> origin/main

# Inside worktree: edit, build, test, commit
cd .worktrees/<topic>
git diff main...HEAD          # Review (R6)

# From main: merge → push → clean up
cd /home/so/Meister
git merge --no-ff <type>/<topic>
git push origin main
git worktree remove .worktrees/<topic> && git branch -d <type>/<topic>
```

`<type>` is `feat` / `fix` / `docs` / `chore`. Do not push feature branches directly.

## 7. Automated Checks

```bash
# Config single-source check: generated_config.h matches ros/config/meister_robot.yaml
python3 tools/gen_config.py --check
```

The repo-wide gate in §16 (`tools/ci_quality_gate.sh`) subsumes the old ad-hoc
`check_header.sh`; that per-session script is not part of the repository.

## 8. Checklist for Configuration Changes

- Changing `MSTE_*` in `platformio.ini` → also update the fallback in `meister_config.h`.
- Changing protocol axis counts → update `generated_config.h` in firmware (generated from `ros/config/meister_robot.yaml`) and expected values in both firmware and PC tests.
- Changing pin numbers → `pio run -e esp32dev -e esp32dev_usbuart` (both envs) and hardware `comm_check`.
- Changing PC C++ code → `colcon test --packages-select umeonigiri_serial_bridge`. Changing firmware → `pio test -e native`.
- Changing physical robot behavior → run all 3 `comm_check` steps.

## 9. Vision A/B Testing (Comparing Models on Identical Input)

Play back the same recording into two configurations to compare. Dark scenes yield no detections and make comparison impossible, so **record with bright lighting and visible objects**.

```bash
# 1) Record input (physical camera)
ros2 bag record -o /tmp/bag_cam /camera/image_raw   # ~25 seconds

# 2) Capture /detections for each config (bag playback + subscriber recorder)
ros/install/umeonigiri_vision/lib/umeonigiri_vision/detection_node --ros-args \
  -p image_topic:=/camera/image_raw -p rate:=30.0 -p inference_threads:=4 \
  -p model_path:=ros/install/umeonigiri_vision/share/umeonigiri_vision/models/yolov8n.onnx &
python3 ros/src/umeonigiri_vision/scripts/record_detections.py \
  --seconds 26 --out /tmp/ab_640.json
ros2 bag play /tmp/bag_cam --rate 1.0

# 3) Repeat for 320 and compare per-frame detection count and class agreement
```

Always record comparison bags in **bright lighting with visible objects** so detections are present.

## 10. Profiling Vision Breakdown

Setting `MEISTER_VISION_PROFILE=1` prints per-frame average pre-processing, inference, and post-processing times to `stderr` every 20 frames. **Feed input faster than compute** (the camera caps at 1–8 Hz, so play back bags at 3–5× speed).

```bash
MEISTER_VISION_PROFILE=1 \
ros/install/umeonigiri_vision/lib/umeonigiri_vision/detection_node --ros-args \
  -p image_topic:=/camera/image_raw -p rate:=30.0 -p inference_threads:=2 \
  -p model_path:=ros/install/umeonigiri_vision/share/umeonigiri_vision/models/yolov8n-320.onnx &

# Run a recorder or rqt concurrently since inference pauses with 0 subscribers
python3 ros/src/umeonigiri_vision/scripts/record_detections.py --seconds 30 --out /tmp/p.json &
ros2 bag play /tmp/bag_cam --rate 5.0
```

Sample output (320 input, pinned to A76, 2 threads):
`[vision-profile] pre 0.9 ms  infer 57.0 ms  post 0.4 ms  (input 320)`

Currently **inference accounts for 98%**, so optimizing pre- or post-processing will not speed it up.

## 11. Viewing Vision Output in RViz

```bash
DISPLAY=:0 ros/src/umeonigiri_vision/scripts/vision_view.sh
# DEVICE=/dev/video0 RATE=30 THREADS=2 MODEL=/path/to/model.onnx ... vision_view.sh
```

- Left panel shows `/detection_image` **with bounding boxes**; tab shows raw `/camera/image_raw`.
- The script launches camera, detector, `robot_state_publisher` (`camera_link` TF), and RViz together. Without TF, RViz shows `Global Status: Warn` and an empty 3D view.
- Because the detection node skips inference with 0 subscribers, `/detections` will not publish until RViz starts (expected behavior).
- Rate check: `ros2 topic hz /detections`, `ros2 topic hz /detection_image`.

## 12. Switching Vision Backends

NPU (RKNN) is the default. To fall back to CPU (ONNX Runtime), pass `backend:=onnx`.

```bash
ros2 launch umeonigiri_vision pc_vision.launch.py                # NPU (default)
ros2 launch umeonigiri_vision pc_vision.launch.py backend:=onnx  # CPU
```

- Both publish `./detections`, `./detection_image`, and `./target`, requiring no changes to the Web UI or arm control.
- The NPU node opens the camera directly. **Do not combine with `use_pc_camera:=true`** (mutually exclusive).
- The RKNN model is chosen from the package `models/` directory in priority order: `yolo11s-640x384-zoo.rknn` (20Hz default), `yolo11l-832x480-zoo.rknn`, `yolo11l-zoo.rknn`, `yolo11m-hybrid-zoo.rknn`, `yolo11m-zoo.rknn`, `yolo11s-640x384-zoo.rknn`, `yolo11s-zoo.rknn`, `yolov8m-zoo.rknn`, `yolov8s-zoo.rknn`, `yolov8n-640x384-zoo.rknn`, `yolov8n-zoo.rknn` (the launch file's fallback path is `yolo11s-zoo.rknn`). Generation steps are in [tools/rknn/README.md](../tools/rknn/README.md).
- In hardware mode, `launch` automatically selects NPU if the model is present.
- **Simulation always uses ONNX.** The NPU binary opens `/dev/video0` directly and cannot read `/camera/image_raw` published by Gazebo. `mapping_nav.launch.py` explicitly sets `backend:=onnx` and `inference_threads:=2`. If the ONNX model is missing, it skips launching the detection node and logs only the download command (avoiding extra crashing processes).
  ```bash
  # *.onnx files are gitignored; download once on first setup.
  ros2 run umeonigiri_vision download_model.py
  # Place the 320 variant (lighter, for simulation) at an explicit path:
  # ros/src/umeonigiri_vision/models/yolov8n-320.onnx
  ```

## 13. Changing ROS Parameters from the Web UI

From the "Parameters" panel in the top-right of the Web UI, select a node to perform `ros2 param set`-equivalent operations. Changes take effect immediately without restarting. Press `P` to toggle the panel.

- The parameter list is fetched only when opening the panel or clicking Reload, avoiding heavy overhead during the 10 Hz map/pose polling loop.
- Types are matched to the node's existing parameter definitions (the UI does not let users pick integer/double/bool/string/array). Type mismatches return HTTP 409 with the reason displayed in the UI status bar.
- Node rejection reasons (such as read-only parameters) are surfaced directly rather than swallowed.
- There is no authentication (same as map/nav). Restrict exposure with `MEISTER_WEBUI_BIND=127.0.0.1`.

Equivalent API calls:

```bash
# List nodes
curl -s http://localhost:8088/api/params/nodes
# List parameters for a node (name/type/value)
curl -s 'http://localhost:8088/api/params?node=%2Fcontroller_server'
# Set a value (returns the applied value on success)
curl -s -X POST http://localhost:8088/api/params \
  -H 'Content-Type: application/json' \
  -d '{"node":"/controller_server","name":"FollowPath.desired_linear_vel","value":0.7}'
# Verify change
ros2 param get /controller_server FollowPath.desired_linear_vel
```

## 14. Eye-in-Hand Camera + NPU Detection + SLAM (Headless)

Launches without RViz or `gz` GUI, with the NPU detector subscribing to the eye-in-hand camera image topic. Measurements, failed attempts, and conclusions are documented in [docs/perf/arm-cam-30fps-slam.md](perf/arm-cam-30fps-slam.md).

```bash
cd ros   # R6
export ROS_DOMAIN_ID=5 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch umeonigiri_autonomy arm_vision_slam.launch.py world:=maze sensor_profile:=lite

# Measure in another shell for 20 seconds each
ros2 topic hz /arm_camera/image_raw
ros2 topic hz /detections
python3 ../docs/perf/measure_rtf.py --seconds 20
ros2 lifecycle get /slam_toolbox
ros2 run tf2_ros tf2_echo map odom
pgrep -a rviz2; pgrep -af 'gz sim'    # Expect no rviz2 / only gz sim -s
cd .. && ./kill.sh                     # Clean up (same domain only)
```

- Defaults: eye-in-hand camera 80×60 at 45 sim Hz, physics step 10 ms, base camera 1 sim Hz. All can be overridden via launch arguments (do not modify Xacro defaults).
- Do not throttle physics with `gz sim -z`, as it slows sensor updates as well (measured 9.6 Hz).
- With `use_topic_input:=false`, `yolo_grasp_node` opens `/dev/video0` as before.

## 15. Controller Teleop (Web UI)

A gamepad plugged into the PC drives the same `/cmd_vel` path as the on-screen pad. Arm it with the **PAD** toggle in the 手動 tab; the browser sends a heartbeat on every poll and the server disarms 2.5 s after the UI stops polling (tab hidden, page closed, network loss).

- Default mapping (DualShock 4, verified against the SDL mapping): left stick Y = forward/back, right stick X = turn, `✕` = stop, deadzone 0.12. Axis indices come from `gamepad_mapping.hpp`.
- Stick input is sampled and forwarded to `TeleopSink` at 100 Hz (10 ms), matching the ESP32 command cadence.
- The controller is armed only while the 手動 tab is open. Switching tabs, pressing 停止, or the emergency cancel disarms it.
- Device override (for a second pad or a different `/dev/input/js*`): `MEISTER_GAMEPAD_DEVICE=/dev/input/js1 ros2 run umeonigiri_webnav umeonigiri_webnav_server`.
- Inspect from a shell: `curl -s http://localhost:8088/api/teleop/gamepad` shows connection, axes, button state, and the applied limits.
- The stick limits follow the 並進速度 / 旋回速度 sliders in the 手動 tab.

## 16. Integrated Quality Gate

Run the whole-repository gate before merging (`AGENTS.md` R6):

```bash
./tools/ci_quality_gate.sh --fast          # config check + mojibake + huge-file guard only
./tools/ci_quality_gate.sh                 # + firmware builds/Unity + tools/WebUI tests
./tools/ci_quality_gate.sh --with-sim-bench  # + headless autonomy benchmark (Track 1 T1.4)
```

- Save ROS test coverage for `BUILD_TESTING=ON ./build` + `colcon test` (§3). The gate's current ROS step runs `./build` (defaults `BUILD_TESTING=OFF`) then `colcon test`, so it builds but does not exercise the ROS 2 gtest suites — run §3 explicitly to cover them.
- Saved maps are written to `$MEISTER_MAPS_DIR` (default `~/.local/share/meister/maps`) and are no longer deleted by `rm -rf ros/install`. Read-only built-in maps are loaded from the package share directory.


## 17. Autonomy Benchmark & Odometry Replay

```bash
tools/run_autonomy_bench.sh --self-test       # metrics pipeline self-check
tools/run_autonomy_bench.sh --all             # S1-S4 headless Gazebo regression (software GL)
python3 ros/src/umeonigiri_autonomy/scripts/replay_odom_bag.py --bag ROSBAG_DIR --self-test
```

- The benchmark forces `LIBGL_ALWAYS_SOFTWARE=1`, `GALLIUM_DRIVER=llvmpipe`, `MEISTER_GL=software`,
  `MEISTER_SENSOR_PROFILE=lite` and rejects a frozen `0.092-0.130 m` `/scan` (P13).
- Results are written to `docs/perf/autonomy/<scenario>.json` and `summary.md`.

## 18. Servo Bus Bench (Waveshare 25514, direct PC control)

`tools/servo_bus` drives FEETECH STS3235 bus servos directly from the PC through a
Waveshare 25514 (Bus Servo Adapter A) without flashing the ESP32. It is used for
wiring checks, position sweeps, and midpoint (`zero`) calibration. Entry point is
`tools/waveshare25514.py`; full details and options are in
[tools/servo_bus/README.md](../tools/servo_bus/README.md).

```bash
# Probe / telemetry (auto-detects the CH343 port, or pass --port)
python3 tools/waveshare25514.py scan --port /dev/ttyUSB0
python3 tools/waveshare25514.py info --port /dev/ttyUSB0 --ids 1-8 --json

# One synchronized move (without --yes it only prints the plan)
python3 tools/waveshare25514.py move --port /dev/ttyUSB0 --ids 1-4 --delta 10 --yes

# Interactive arm zero calibration (default IDs 5,6,7 = J1, J3, J4):
# release torque -> align straight up (+Z) -> Enter writes Reg 40 = 128 (midpoint 2048)
python3 tools/waveshare25514.py zero --port /dev/ttyUSB0
# Compute software offsets for ros/config/meister_robot.yaml without EEPROM writes
python3 tools/waveshare25514.py zero --port /dev/ttyUSB0 --soft-offset
```

- Protocol encoding, echo filtering, telemetry scaling, sweep control and CSV output are covered by `pytest tools/tests/test_servo_bus.py` (in-memory STS simulator). **A physical board/servo run is ★要確認★** (not yet performed).
- The 25514 board is rated **5 A** total, so the practical simultaneous servo count is a power/wiring/thermal limit, not a protocol one.
