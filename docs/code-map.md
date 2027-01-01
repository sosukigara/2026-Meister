# Code Map

> Target repository: `sosukigara/2026-Meister` | Created: 2026-09-27 | Updated: 2026-12-30
> This file summarizes on a single page which files in this repository do what and what they depend on. **Design decisions belong in the respective design docs, and requirements belong in features.** This file is strictly a map.

---

## 1. Overview

Semi-distributed architecture. **Real-time control runs on the ESP32; perception and decision-making run on the PC (ROS 2).**

```
┌──────────────────────── PC (Ubuntu / ROS 2 Jazzy) ────────────────────────┐
│  umeonigiri_webnav    Web UI (HTTP + MJPEG, :8088)                         │
│  umeonigiri_autonomy  Nav2 / SLAM / launch scripts                         │
│  umeonigiri_vision    RKNN YOLO11s detection (ONNX yolov8n fallback)       │
│  umeonigiri_serial_bridge  ⇅ UART ⇅ ESP32 bridge  ← ★ Sole PC–ESP32 link  │
└────────────────────────────────┬───────────────────────────────────────────┘
                                 │  USB-UART / USB cable
                                 │  115200 bps, fixed-length binary, XOR checksum
┌────────────────────────────────┴───────────────────────────────────────────┐
│  firmware/main_board/  (ESP32-WROOM-32, PlatformIO + Arduino)              │
│  main.cpp              setup/loop and wiring only (77 lines)               │
│  command_dispatch.*    RX frame → mechanisms (holds chassis & arm members) │
│  base_chassis.* arm.* feedback.*  mechanisms and FB_STATE TX               │
│  hal/*                 LEDC / servo / motor / protocol UART / bus codec    │
│  hal/generated_config.h  Constant table generated from YAML (pins/rates/BE)│
│  meister_protocol.*    Protocol codec (Arduino-independent, native-testable)│
│  [Implemented] Bus servo: arm J1/J3/J4/gripper (MSTE_ENABLE_BUS_SERVO=1)   │
└────────────────────────────────────────────────────────────────────────────┘
```

---

## 2. ROS 2 Packages (`ros/src/`)

| Package | Role | Entry Points | Dependencies |
|---|---|---|---|
| `umeonigiri_arm_kinematics` | Shared 4-DOF arm analytical IK (`arm_ik_4dof.hpp`) | Header-only library | — |
| `umeonigiri_description` | URDF / spawn / full-system launch | `launch/all_system.launch.py`, `launch/spawn.launch.py`, `urdf/arm_camera.xacro` (eye-in-hand camera) | — |
| `umeonigiri_autonomy` | Nav2 / SLAM / evaluation tools (`ament_cmake`) | `launch/*.launch.py` (`arm_vision_slam.launch.py` = headless all-in-one launch for eye-in-hand camera + NPU + SLAM), `generate_map` / `waypoint_follower` / `nav_mode_manager` / `chassis_4ws_gazebo_bridge` / `active_suspension_controller` (C++), `umeonigiri_nav_plugins` (planner/controller/smoother/checker plugins) | `umeonigiri_description`, `umeonigiri_serial_bridge`, `umeonigiri_lidar`, `umeonigiri_vision`, `umeonigiri_webnav`, Nav2 |
| `umeonigiri_vision` | RKNN NPU YOLO11s detection → `detections` (ONNX yolov8n fallback for simulation/CPU) | `yolo_grasp_node` / `detection_node` / `hand_landmarks_node` / `pc_camera` / `vision_web` (all C++) | OpenCV, RKNN, ONNX Runtime |
| `umeonigiri_webnav` | Web UI (map, pose, path, vision monitor, arm manual/3D view) | `umeonigiri_webnav_server` (C++) | `umeonigiri_description`, `umeonigiri_arm_kinematics` |
| `umeonigiri_serial_bridge` | **`/cmd_vel` → UART frame, `/esp32/state` ← `FB_STATE`** | `umeonigiri_serial_bridge` / `umeonigiri_comm_check` / `umeonigiri_hz_measure` / `umeonigiri_foc_bridge` / `umeonigiri_imu_bridge` (all C++) | `libserial`, firmware protocol sources |
| `umeonigiri_lidar` | LD-D500 LiDAR → `/scan` with deskew & 3D IMU tilt compensation (vendored, MIT) | `d500_node` (C++) | `rclcpp`, `rclcpp_components`, `sensor_msgs`, `nav_msgs` |
| `umeonigiri_moveit_config` | 4-DOF virtual arm MoveIt 2 config, Gazebo bridge, auto-grasp | `auto_grasp.launch.py`, `demo.launch.py`, `arm_gazebo_bridge`, `arm_serial_bridge`, `sim_target_detector`, `auto_grasp_node` | `umeonigiri_description`, `umeonigiri_arm_kinematics`, MoveIt 2 |

### Inside `umeonigiri_serial_bridge` (PC–ESP32 interface — critical path)

Migrated from `ament_python` to `ament_cmake` on 2026-10-05; package name, namespaces, and executable names were unified to `umeonigiri_serial_bridge` / `umeonigiri_*` on 2026-11-20, along with `launch/` file names.

| File | Role | Notes |
|---|---|---|
| `include/.../frames.hpp` / `src/frames.cpp` | Frame assembly and **range clamping** | Uses `hal/generated_config.h` ranges as the single definition |
| `include/.../stream_parser.hpp` | Incremental parser (handles split UART reads) | Thin wrapper around `ParseFrame` in `firmware/main_board/src/meister_protocol.cpp` |
| `include/.../serial_io.hpp` | `SerialIo` abstraction (`Read` / `Write` / `Flush` / DTR / RTS) | `libserial` 1.0.0 `Read(numberOfBytes=0, msTimeout=0)` reads nothing; read available bytes via `GetNumberOfBytesAvailable()` |
| `include/.../kinematics.hpp` | `Twist` → (steering angle, velocity) conversion | Pure functions; uses `std::nearbyint` to match Python `round()` (round-half-to-even) |
| `include/.../bridge_core.hpp` | ROS-independent core (watchdog, quarantine, reopen, RX loop) | `Clock` is injected for deterministic gtest without real-time waits; broken links are quarantined to avoid `libserial` dtor exceptions |
| `include/.../odometry_publisher.hpp` / `src/odometry_publisher.cpp` | `/odom` and `odom -> base_footprint` TF | Serializes commanded velocity and IMU yaw with a single mutex; default 50 Hz (`odom_rate_hz`) |
| `include/.../feedback_publisher.hpp` / `src/feedback_publisher.cpp` | `/esp32/state` and `/imu/data` | Isolates publishing from the node |
| `src/serial_bridge_node.cpp` | `rclcpp` node; adapters and timers for `BridgeCore` | Owns UART exclusively on hardware; 777 lines (ROS param wiring grew it since the 284-line original) |
| `src/comm_check.cpp` + `comm_check_main.cpp` | Bench verification CLI (3 steps: `uplink` / `downlink` / `err_flag`) | ROS-independent |
| `src/feedback_hz_measure.cpp` + `feedback_hz_measure_main.cpp` | `FB_STATE` rate measurement CLI | ROS-independent |

> **Eliminated dual Python/C++ protocol definitions.** `CMakeLists.txt` compiles `include/meister_protocol.h` and `src/meister_protocol.cpp` directly via relative paths. Changing axis counts only requires updating `meister_config.h` constants and firmware tests. The PC-side range clamping also reads the same `generated_config.h`, leaving no duplicate definitions.

### Inside `umeonigiri_webnav` (Web UI Server)

Migrated from `ament_python` to `ament_cmake` on 2026-10-17, adding the vision monitor (`/detection_image` MJPEG stream and detection list) on the same day. Renamed from `meister_web_nav` to `umeonigiri_webnav` on 2026-11-20, with the executable unified to `umeonigiri_webnav_server` (only two entry points: launch and `ros2 run`).

| File | Role | Notes |
|---|---|---|
| `include/.../map_cache.hpp` / `src/map_cache.cpp` | Map cropping, PNG encoding, ETag versioning | OpenCV `imencode` to PNG; crops to known cells with 5% padding (minimum 2) |
| `include/.../vision_cache.hpp` / `src/vision_cache.cpp` | Vision image JPEG encoding, detection list, fps/staleness tracking | Validates `msg.step` and encoding before wrapping in `cv::Mat` (no `cv_bridge`); preview downscaled to max width 480 px at JPEG quality 45 to fit the Orange Pi WiFi link |
| `include/.../ports.hpp` | ROS-independent interfaces (`MapSource` / `VisionSource` / `NavSink` / `ModeSink` / `ParamSource` / `TeleopSink` / `GamepadSink`) | gtest stubs reuse the real `MapCache`/`VisionCache` |
| `include/.../gamepad_mapping.hpp` / `src/gamepad_mapping.cpp` | Gamepad sticks/✕ → `(vx, wz)` with deadzone and sign inversion | Pure function; DualShock 4 defaults from SDL (`lefty:a1`, `rightx:a3`, `a:b0`) |
| `include/.../linux_joystick.hpp` / `src/linux_joystick.cpp` | Non-blocking `/dev/input/js*` joydev reader | `JSIOCGNAME/AXES/BUTTONS` at open; ENODEV closes the fd so the worker can reconnect |
| `include/.../gamepad_worker.hpp` / `src/gamepad_worker.cpp` | Streams stick input to `TeleopSink` only while the Web UI arms it | 2.5 s UI heartbeat timeout auto-disarms; `✕` holds zero; 100 Hz (10 ms) poll |
| `include/.../gamepad_routes.hpp` / `src/gamepad_routes.cpp` | `/api/teleop/gamepad` status and `enable` / `heartbeat` / `limits` | Arming returns 409 when the pad is disconnected; limits clamp to `kTeleopMax*` |
| `include/.../map_listener.hpp` / `src/map_listener.cpp` | `rclcpp` node subscribing to `/map` and `/tf`, implementing `MapSource` | `MetadataOf` resides solely in `map_cache.cpp` |
| `include/.../vision_listener.hpp` / `src/vision_listener.cpp` | `rclcpp` node subscribing to `/detection_image` and `/detections`, implementing `VisionSource` | Subscriptions are created/destroyed only on a 200 ms timer (executor thread) |
| `include/.../nav_worker.hpp` / `src/nav_worker.cpp` | Worker wrapping the Nav2 action client | Calls `nav2_msgs::action::NavigateToPose` directly in C++ |
| `include/.../http_app.hpp` / `src/http_app.cpp` | `httplib` routing, conditional GET, JSON parsing | Quoted ETags, weak comparison, multi-header support; `ConfigureServer` sets `TCP_NODELAY` and keep-alive |
| `include/.../vision_routes.hpp` / `src/vision_routes.cpp` | Vision monitor endpoints (status, snapshot, MJPEG, ON/OFF) | MJPEG uses chunked encoding; returns 204 when monitor is OFF |
| `include/.../param_worker.hpp` / `src/param_worker.cpp` | `ros2 param`-equivalent list/get/set | Dedicated executor; calls `/list_parameters`, `/get_parameters`, `/set_parameters`; matches existing node parameter types |
| `include/.../param_routes.hpp` / `src/param_routes.cpp` | Parameter API (`/api/params`, `/api/params/nodes`) | List returns `{"parameters":[{"name","type","value"}]}`; set failure returns 409 with the node's reason |
| `include/.../http_support.hpp` / `src/http_support.cpp` | JSON/ETag, MIME, static serving, path-traversal protection | Static files cached in memory keyed by `(mtime, size)`; `..` collapsed lexically |
| `src/umeonigiri_webnav_server.cpp` | Entry point wiring `MapListener` / `VisionListener` / `NavWorker` / `ModeWorker` / `ParamWorker` | Binds `0.0.0.0:8088` (configurable via `MEISTER_WEBUI_BIND`; default exposes all interfaces for LAN access); listen socket is `FD_CLOEXEC` so `rosbag` children cannot keep 8088 bound; retries the bind for 10 s because the previous stack may still be releasing the port; logs `[umeonigiri_webnav] Web UI ready at http://localhost:8088 (bind ...)` |
| `include/.../webui_bind.hpp` / `src/webui_bind.cpp` | Web UI port constant and the bounded bind-retry loop | Pure retry/timeout logic (no sockets), so it is covered by `test/test_webui_bind.cpp` |
| `include/.../arm_manual.hpp` / `src/manual_arm_controller.cpp` / `src/arm_worker.cpp` / `src/arm_routes.cpp` | Arm manual jogging: `/api/arm/manual/{status,apply,stop}`; `ManualArmController` holds the target and `ArmWorker` applies it | Joint limits and rate shared with `umeonigiri_arm_kinematics` |
| `include/.../robot_model_routes.hpp` / `src/robot_model_routes.cpp` | `/api/robot/urdf` and `/api/robot/meshes/*.stl` for the Web UI 3D arm view | Serves the URDF + STLs the browser renders with vendored three.js (`webui/vendor/three/`) |
| `webui/js/arm_manual.js` `arm_view3d.js` `arm_kinematics.js` `urdf_loader.js` | 4-DOF arm manual panel, 3D view, forward-kinematics mirror, URDF/STL loader | Buildless ES modules; kinematics mirrors `arm_ik_4dof.hpp` |
| `test/test_map_cache.cpp` `test/test_http_app.cpp` `test/test_map_listener.cpp` `test/test_vision_cache.cpp` `test/test_vision_routes.cpp` `test/test_param_routes.cpp` `test/test_gamepad_mapping.cpp` `test/test_gamepad_routes.cpp` `test/test_arm_manual.cpp` `test/test_arm_routes.cpp` | gtest | ROS-independent; pins `MapCache`/ETag/metadata/vision/parameter/gamepad/arm API contracts (shares `test/stub_param_source.hpp`) |
| `launch/umeonigiri_webnav.launch.py` | Launch file | Kept in Python |
| `webui/index.html` `webui/style.css` `webui/app.js` `webui/js/*.js` | Dashboard UI and ES modules | Buildless vanilla JS; MJPEG attached after `load`; `js/param_panel.js` handles parameter editing (fetches list only when opened) |

### Inside `umeonigiri_vision` (Detection Infrastructure)

Migrated from `ament_python` to `ament_cmake` on 2026-10-05. Executable names remain unchanged from the Python version, so `launch/`, `scripts/launch_vision.sh`, and `kill.sh` work without modification. Four nodes: object detection, hand keypoints, PC camera, and NPU detection.

| File | Role | Notes |
|---|---|---|
| `include/.../letterbox.hpp` / `src/letterbox.cpp` | 640×640 square letterbox (gray 114 padding) | Uses `std::nearbyint` for round-half-to-even parity with Python `round()` |
| `include/.../nms.hpp` / `src/nms.cpp` | Non-maximum suppression | **OpenCV 4.6 C++ returns `void` with the 5th argument as an out-parameter** (different API shape from Python) |
| `include/.../onnx_session.hpp` / `src/onnx_session.cpp` | Thin ONNX Runtime wrapper (pimpl) | Enforces 1 input / 1 output, static rank 4; `Ort::Env` shared per process |
| `include/.../yolo_detector.hpp` / `src/yolo_detector.cpp` | Detector and post-processing (84-element grid scan, argmax, xyxy decode) | `score_threshold` passed to NMS is `0.0` (confidence already filtered here) |
| `include/.../hand_landmark_detector.hpp` / `src/hand_landmark_detector.cpp` | Hand keypoints; infers NCHW / NHWC from shape | **[NEEDS VERIFICATION]** Primary model info not obtained; contract migrated to [docs/appendix/migrated-comment-knowledge.md](appendix/migrated-comment-knowledge.md) §1 |
| `include/.../image_util.hpp` / `src/image_util.cpp` | `sensor_msgs/Image` ⇄ `cv::Mat` (9 encodings) | No `cv_bridge`; rejects unknown encodings (reading as `uint8` fails silently) |
| `include/.../draw.hpp` / `src/draw.cpp` | Bounding box and label drawing | Does not mutate input |
| `src/detection_node.cpp` | `rclcpp` node `umeonigiri_vision`; skips inference when subscriber count is 0 | Does not drop subscription on inference failure |
| `src/hand_landmarks_node.cpp` | `rclcpp` node `hand_landmarks`; publishes an empty array **once** when `hand_timeout_sec` expires | Detection timestamp is **processing completion** time (slow inference eats into timeout budget) |
| `src/pc_camera_node.cpp` | `rclcpp` node `pc_camera`; publishes `/camera/image_raw` via `cv::VideoCapture` | Logs error and reopens periodically if device is absent instead of crashing |
| `src/yolo_grasp_node.cpp` / `src/rknn_yolo.cpp` / `src/rknn_fastsam_boxes.cpp` | `rclcpp` node `yolo_grasp`; NPU YOLO inference + FastSAM-S class-agnostic proposals + grasp candidates; `use_topic_input:=true` subscribes to ROS image topic | V4L2 direct capture default; YOLO runs on NPU cores 0-1 and FastSAM on core 2; frames are stamped with the reconstructed V4L2 capture time (publish is event-driven, `vision_output_fps` 30, `vision_display_fps` 30) |
| `include/.../detection_msg.hpp` / `publish_rate_gate.hpp` | Detection message `id`/numeric ID contract and publish rate cap | Both pinned by gtest |
| `scripts/download_model.py` | Model downloader | **Kept in Python**; network fetch only, porting to C++ would just add a `libcurl` dependency |

> `cv_bridge` is not used. Some environments fail to import it due to `numpy` 2.x ABI incompatibility, and guessed conversions fail silently, so conversion is isolated in `image_util.hpp` (R2).

> `hand_landmarks.onnx` is `.gitignore`d and **primary model details have not been obtained**. Assumptions regarding input (static 4D, `channels == 3`), output `(1, K, 3)` with `K = 21`, and MediaPipe 21-point index ordering are deferred until measured directly on the actual model (R4). See [docs/appendix/migrated-comment-knowledge.md](appendix/migrated-comment-knowledge.md) §1 for details and the BGR/normalization contract.

---

## 3. Firmware (`firmware/main_board/`; `firmware/foc_rover/` is a separate PlatformIO project for MKS ESP32 FOC V2.0)

### Current State (2026-09-27, Post-Split)

| File | Lines | Role | Notes |
|---|---|---|---|
| `src/main.cpp` | 77 | `setup`/`loop` and wiring only | Arduino dependencies guarded with `#ifdef ARDUINO` |
| `src/command_dispatch.cpp` | 284 | RX FSM (header → type → payload → checksum) and dispatch to mechanisms | Holds chassis and arm as member instances |
| `src/base_chassis.cpp` / `src/arm.cpp` | 233 / 309 | Drive base (protocol has 6ch steering; physical robot has 4-wheel steering — see `robot:` section), 4-DOF arm (yaw, shoulder, elbow, wrist) + gripper | No static instances; initializer list shows construction order |
| `src/feedback.cpp` | 166 | Periodic `FB_STATE` transmission | Interval defined by `config::kFeedbackIntervalMsActive` (`meister_config.h`) |
| `src/hal/*.cpp` | 40–525 | LEDC wrapper / PWM servo / console servo / motor / protocol UART / bus codec / BNO055 IMU | Isolates 2.x vs 3.x API differences |
| `include/hal/generated_config.h` | Generated | Generated from `ros/config/meister_robot.yaml` via `tools/gen_config.py` (Python output removed 2026-10-05) | Shared by both firmware and PC-side bridge |
| `include/meister_config.h` | Handwritten | `MSTE_*` macros and backend selection only; constants live in generated file | Includes the generated header |
| `include/meister_protocol.h` | 202 | `TypeId`, axis counts, value ranges, sizes, `Frame` struct, function declarations | Compiled directly by PC bridge — no dual definitions |
| `src/meister_protocol.cpp` | 382 | Encode / decode / checksum | Arduino-independent |
| `test/test_protocol/` `test/test_bus_protocol/` `test/test_kinematics/` | — | Unity tests (`pio test -e native`, 65 cases) | All Arduino-independent |

### Pin Assignment Duplication Resolved

`platformio.ini` `build_flags` supplies `-D`, and `include/meister_config.h` holds fallbacks and constant tables (`kSteerPins` / `kArmPins` / `kGripperPin`; DC motor drive moved to the FOC board so `kMotorPins` was removed). `src/` never reads configuration `MSTE_*` values directly; the one exception is `MSTE_LOG` in `src/main.cpp` and `src/imu_reporter.cpp`, which is a logging macro, not a tunable.

### Planned Structure (Agreed 2026-09-27; `main.cpp` Split and `meister_config.h` Consolidation Complete)

```
firmware/
├── main_board/               PlatformIO project for MSTE binary protocol
│   ├── include/
│   │   ├── meister_config.h        ★ Single source of truth for config (pins / servo IDs / axes / ranges)
│   │   ├── meister_protocol.h      Protocol codec (axis counts derived from config)
│   │   └── hal/
│   │       ├── ledc_pwm.h           LEDC wrapper (arduino-esp32 2.x/3.x compatible)
│   │       ├── servo.h              IServoChannel abstraction (1 impl = 1 axis of 1 mechanism)
│   │       ├── pwm_servo.h          PWM servo (DS 150kg, steering, etc. at 50 Hz LEDC)
│   │       ├── bus_protocol.h       STS/SCS packet codec (Arduino-independent, host-testable)
│   │       ├── bus_servo.h          Bus servo (STS3215, etc.)
│   │       └── motor.h              DC motor (velocity → duty cycle + direction)
│   ├── src/
│   │   ├── meister_protocol.cpp
│   │   ├── hal/{ledc_pwm,pwm_servo,bus_protocol,bus_servo,motor}.cpp
│   │   ├── base_chassis.{h,cpp}     Chassis: 6 motors + 4 steering + 4 rockers
│   │   ├── arm.{h,cpp}              Arm: 1 shoulder (PWM) + 5 bus
│   │   ├── command_dispatch.{h,cpp} Frame → mechanisms
│   │   ├── feedback.{h,cpp}         FB_STATE transmission
│   │   └── main.cpp                 setup/loop and wiring only (~50 lines)
│   └── test/
│       ├── test_protocol/          Existing (unchanged)
│       ├── test_kinematics/        Pure kinematics functions (native)
│       └── test_bus_protocol/      New: bus codec (native)
└── foc_rover/                Unified PlatformIO project (MKS ESP32 FOC V2.0, LA8308 90KV @ 12 V, 3 roles × M0/M1)
```

**Dependency direction** (strictly unidirectional):

```
main.cpp → command_dispatch → base_chassis / arm → hal/* → Arduino
                ↓
        feedback
                          hal/bus_protocol ← Arduino-independent (native test)
```

`hal/bus_protocol` must not include Arduino. This is essential for running host-side tests via `pio test -e native`.

### Actuator Configuration (Synced with `ros/config/meister_robot.yaml`)

| Section | Type | Count | Control Method |
|---|---|---|---|
| Wheel drive | Eaglepower LA8308 90KV (1:20) + AS5600 | 6 | 3× MKS ESP32 FOC V2.0 (USB) |
| Rocker / bogie axes | DS servo 150 kg | 4 | PWM (`GPIO 4, 21, 18, 19`) |
| Steering (4WS) | FEETECH STS3235 12V | 4 | Bus IDs 1–4 (Waveshare 25514 via ESP32 `Serial1`) |
| Arm J2 (shoulder pitch) | RDS51150 / RDS5160 (verify physical model) | 1 | PWM (`GPIO 23`) |
| Arm J1 / J3 / J4 / Gripper | FEETECH STS3235 12V | 1 + 1 + 1 + 1 | Bus IDs 5, 6, 7, 8 (Waveshare 25514 via ESP32 `Serial1`) |

> Protocol v2 axis counts (`steering 4ch` / `arm 4ch` / `gripper 1ch` / `rocker 4ch`) are derived from `ros/config/meister_robot.yaml` → `hal/generated_config.h`. See [docs/hardware-configuration.md](hardware-configuration.md) for wiring and power details.

---

## 4. Test Entry Points

| Target | Command | Current Status |
|---|---|---|
| Firmware protocol / bus codec / kinematics | `cd firmware/main_board && pio test -e native` | 65 cases |
| ROS 2 C++/pytest suites (all packages) | `BUILD_TESTING=ON ./build && cd ros && colcon test` | bridge, vision, webnav, autonomy, lidar, moveit_config |
| Bridge only (C++, gtest) | `colcon test --packages-select umeonigiri_serial_bridge` | 159 gtest cases |
| Vision (C++, gtest) | `colcon test --packages-select umeonigiri_vision` | 111 gtest cases (no real model required) |
| Python bench tools / WebUI Node tests | `pytest tools/tests` and `node --test ros/src/umeonigiri_webnav/test/*.mjs` | see `tools/ci_quality_gate.sh` |
| Firmware build | `cd firmware/main_board && pio run -e esp32dev -e esp32dev_usbuart -e esp32s3dev_usbuart` | 3 envs |
| Full build | `./build` | 8 packages |
| Communication check | `ros2 run umeonigiri_serial_bridge umeonigiri_comm_check --port /dev/ttyUSB0` | 3 steps |
| `FB_STATE` rate measurement | `ros2 run umeonigiri_serial_bridge umeonigiri_hz_measure --port /dev/ttyUSB0 --expect-hz 100` | — |

---

## 5. Configuration Files

| Location | Role |
|---|---|
| `firmware/main_board/platformio.ini` | Build envs and `MSTE_*` overrides (defaults live in `firmware/main_board/include/meister_config.h`) |
| `ros/src/umeonigiri_description/config/*.yaml` | URDF / Nav2 parameters / bridge (for `ros_gz`; **excludes** serial config) |
| `build` / `launch` / `kill.sh` | Root build and launch scripts (`scripts/` holds the optional launchers `launch_arm_gasp.sh`, `launch_vision.sh`, `rviz_remote.sh`, `pwm_servo`). Launch scripts default `ROS_AUTOMATIC_DISCOVERY_RANGE` to `${MEISTER_DISCOVERY_RANGE:-SUBNET}` (override with `MEISTER_DISCOVERY_RANGE=LOCALHOST` to restrict to localhost; **child processes only**, not inherited by `ros2` CLI in separate terminals) |
| `firmware/foc_rover/`, `firmware/foc_sensorless/`, `firmware/m5stack_imu/`, `firmware/imu_preview/`, `firmware/pwm_servo_adjust/` | Independent PlatformIO firmware projects: MKS ESP32 FOC V2.0 drive (sensored & sensorless), M5Stack Tab5 BMI270 IMU, GY-BNO055 preview, and a standalone PWM servo bench (`firmware/foc_test/` was removed, merged into `foc_rover/`) |
| `android/meister-vision/`, `android/meister-skeleton/`, `tools/`, `scripts/` | `MeisterVision` Android helper app, MediaPipe hand-landmark prototype, utility scripts (`gen_config.py`, `verify_urdf_render.py`, `ci_quality_gate.sh`, `run_autonomy_bench.sh`, `servo_bus/`, `waveshare25514.py`, `tests/`, `fastsam/`, `grasp/`, `rknn/`, `voice_cmd_proto/`, `vision/`, `nlu_train/`, `rocker_bogie_sim/`), and the fast launch/build C++ helpers under `scripts/` |

---

## 6. Checklist for Configuration Changes

- Changing `MSTE_*` in `firmware/main_board/platformio.ini` → also update the fallback in `firmware/main_board/include/meister_config.h` (`ros/src/` never references macros directly).
- Changing protocol axis counts → edit `ros/config/meister_robot.yaml` and run `python3 tools/gen_config.py`. The generated `generated_config.h` is consumed by both firmware and the PC bridge.
- Changing pin numbers → `pio run -e esp32dev -e esp32dev_usbuart` (both envs required) and hardware `comm_check`.
- Changing firmware C++ → `cd firmware/main_board && pio test -e native`. Changing ROS package C++ → `colcon test --packages-select <pkg>`.
- Changing physical robot behavior → run all 3 `comm_check` steps (`uplink` / `downlink` / `err_flag`).

## 7. Communication Rate Decisions (Agreed 2026-09-27)

| Target | Rate | Implementation | Rationale |
|---|---|---|---|
| PC → ESP32 commands | On arrival (Nav2 10–20 Hz) | Send frame immediately in `_on_cmd_vel` | Resending identical values adds no information |
| ESP32 command application | **100 Hz** (10 ms) | `MSTE_CONTROL_HZ`; ESP32 reapplies latest command every cycle | Control loop rate; line utilization dropped 41% → 15% |
| ESP32 → PC `FB_STATE` | **100 Hz** | `MSTE_FEEDBACK_HZ` (determined by measurement) | `firmware/main_board/README.md` "Measuring Communication Rates" |
| STS commands (`SYNC_WRITE`) | 100 Hz capable | Reaches 9 servos in 1 packet ≈0.33 ms | Ample bandwidth headroom |
| STS status readback | Full refresh 30–40 ms | Round-robin with `MSTE_BUS_READ_CHUNK` | Half-duplex turnaround (0.5–2 ms/servo) accumulates serially |

### Unverified Values (Not Filled In by Guesswork)

| Item | Current Value | Status |
|---|---|---|
| `MSTE_BUS_RESP_TIMEOUT_US` | 3000 µs | **To verify on physical bus** |
| `MSTE_BUS_INTER_FRAME_GAP_US` | 200 µs | **To verify on physical bus** |
| `reg::eprom::*` / `reg::sram::*` addresses | Values in respective tables | **Verified** for FEETECH STS3235 12V (`kRegisterMapVerified=true`) |
| `reg::kStepsPerRev` | 4096 | **Confirmed** from STS3235 datasheet (360°/4096 = 0.088°/step; see `docs/datasheets/README.md`) |

Primary sources (Feetech official Python SDK 1.0.0 and STS3235 datasheet) confirm instruction codes, frame structure, checksum calculation `~(sum(tx[2..L-2])) & 0xFF`, error bits, ID range, and 4096-step resolution. Verify bus timing margins on hardware.
