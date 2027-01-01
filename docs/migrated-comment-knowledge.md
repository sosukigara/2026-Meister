# Knowledge Migrated from Code Comments

> Design rationale, hardware/model contracts, and benchmark measurements extracted from source comments so inline comments stay concise.
> Authoritative physical constants live in `ros/config/meister_robot.yaml` (`robot:`) and `docs/datasheets/`.

---

## 1. Vision & Model Contracts

### Hand Landmark ONNX Contract (Pending Model Verification)
Source: `ros/src/umeonigiri_vision/include/umeonigiri_vision/hand_landmark_detector.hpp` (`hand_landmarks.onnx` is gitignored and has not been verified against primary model metadata).

- **Input**: Static 4D tensor with 3 channels, probed as either NHWC `(1, S, S, 3)` or NCHW `(1, 3, S, S)` where `S` is the square input side length (default `224`). Dynamic shapes or non-3-channel inputs throw `std::runtime_error`. Assumes RGB input regardless of tensor name.
- **Output**: `(1, K, 3)` float32, default `K = 21` (`[:, 0] = x`, `[:, 1] = y` normalized `0.0–1.0` in letterboxed canvas coordinates, `[:, 2] = score` in `0.0–1.0`).
- **Keypoint Order**: Assumes MediaPipe 21-point convention (`0` = wrist, `1–4` = thumb, `5–8` = index, `9–12` = middle, `13–16` = ring, `17–20` = pinky). `K` is configurable to prevent silent index misreads across models.
- **Overall Confidence**: Computed as `min(landmark_scores)` rather than the mean so a single failed keypoint is not masked.
- **No-Hand Publishing Contract** (`hand_landmarks_node.cpp`):
  - Suppresses publishing for `hand_timeout_sec` (default `0.5` s, ~2.5–5 frames at 5–10 Hz wrist camera rate) to absorb brief shadow/vibration dropouts.
  - After `hand_timeout_sec` elapses, publishes a single empty `PoseArray` and stays silent until a hand reappears. Nothing is published if no hand has ever been seen.
  - Orientations use identity quaternions (`w = 1.0`) because zero-initialized quaternions are invalid rotations.
  - `last_detection_time_` is stamped after inference completes so slow frames do not eat into the timeout window.
  - Missing model files throw in the constructor and exit `main()` with code `1` (instead of aborting with `134`).

### Detection, Letterbox & NMS Contracts (`umeonigiri_vision`)
- **`Detection2D` Fields** (`detection_msg.hpp`): `Detection2D.id` carries the human-readable `class_name` (displayed by the Web UI monitor), while `results[0].hypothesis.class_id` carries the numeric `class_id`. Omitting either causes the UI to show `unknown`.
- **YOLO Output & Class-Aware NMS** (`yolo_detector.hpp`, `rknn_yolo.cpp`, `nms.hpp`): ONNX output shape is `(1, 84, N)` (`[4 bbox + 80 classes]`, `N = 8400` at `640`, `2100` at `320`). Both CPU (`YoloDetector`) and NPU (`RknnYolo`) use class-aware float NMS to avoid integer `cv::Rect` rounding drift and cross-class suppression (e.g., `backpack` on `person`); `nms.hpp` delegates to `cv::dnn::NMSBoxes` for Python/OpenCV parity.
- **Letterbox Rounding** (`letterbox.hpp`): Uses `std::nearbyint` (round-half-to-even) to match Python `round()` on even dimensions (`640`), and skips `cv::resize` when `scale == 1`. `LetterboxInto()` writes directly into a preallocated `cv::Mat` and only fills padding strips, avoiding per-frame 1.2 MB reallocations.
- **RKNN `score_sum` Pruning** (`rknn_yolo.cpp`): 9-output Rockchip zoo RKNN models include a `score_sum` (`1x1xHxW`) tensor. Scanning `score_sum` first prunes empty cells in `O(cells)` before class iteration (~25–48× speedup on COCO-80, >100× on OIV7-601), dequantizing only surviving int8 anchors.
- **Python DFL Pre-Filtering** (`yolo_grasp_stream.py`): Filtering by raw logit threshold (`log(t / (1 - t))`) before DFL `exp`/`softmax` reduces decoding from 8,400 anchors to a few dozen.
- **ONNX Runtime & OpenCV Threading** (`onnx_session.cpp`, `detection_node.cpp`, `yolo_grasp_node.cpp`):
  - On RK3588 (4× Cortex-A76 + 4× Cortex-A55), `intra_op_threads` defaults to `4` so inference stays on the Cortex-A76 cluster. `OnnxSession::RunInto` wraps `cv::Mat::ptr<float>()` directly into `Ort::Value::CreateTensor` and reuses the output buffer (saving a 4.91 MB copy).
  - `yolo_grasp_node` caps OpenCV threads (`opencv_threads = 2`) to avoid starving Nav2/SLAM.
  - `BgrViewOrConvertFromImageMsg` and `cv::Mat` refcounting avoid 921 KB/frame clones on `bgr8` inputs; annotated image drawing is skipped when there are no subscribers.
- **V4L2 Capture & Pacing** (`pc_camera_node.cpp`, `detection_node.cpp`):
  - USB 2.0 `YUYV` caps `640×480` at 10–15 fps; requesting `MJPEG` enables 30 fps.
  - `CAP_PROP_BUFFERSIZE = 1` drops every other frame (15.6 fps on a 30 fps camera); `BUFFERSIZE = 2` sustains 30 fps while bounding latency to 1 frame.
  - `detection_node` uses condition-variable wakeup + `sleep_until` rate capping instead of fixed-period polling (which beat-collides with ~30 Hz cameras down to 15 Hz).
- **Low-Res DFL Jitter Filter** (`box_center_filter.hpp`): At low resolutions (e.g., `80×60`), DFL quantization causes multi-pixel center jitter; `BoxCenterFilter` applies per-class EMA smoothing (`alpha = 0.25`) and resets on jumps > `12.0` px.
- **Target Selector** (`target_selector.hpp`): Uses α-β Kalman gains (`alpha_pos = 0.70`, `beta_vel = 0.25`) to smooth target jitter while driving or moving the arm.
- **`download_model.py`**: Kept in Python for `urllib` 302 redirect handling and size validation (5–30 MiB around `~12.3 MiB` `yolov8n.onnx`), avoiding a `libcurl` C++ dependency.

---

## 2. Web UI & HTTP Server (`umeonigiri_webnav`)

- **HTTP Socket & Thread Pool** (`http_app.hpp`, `http_app.cpp`):
  - `set_tcp_nodelay(true)` avoids Nagle + delayed ACK 40 ms stalls on keep-alive connections (measured `p50` dropped from **42 ms to 0.4 ms**).
  - `keep_alive_max_count` raised from `5` to `1000` (`10 s` timeout) to prevent TCP reconnect churn under UI polling.
  - `kThreadPoolSize = 32` prevents keep-alive polling (~6 connections/tab) and long-lived MJPEG streams from exhausting `httplib`'s default pool (`max(8, cores)`), which caused 5 s `/api/pose` timeouts with 8 MJPEG streams.
  - `CPPHTTPLIB_LISTEN_BACKLOG` is compiled into the shared `libhttplib` library and cannot be overridden via headers.
- **Map Caching & PNG Encoding** (`map_cache.hpp`, `map_cache.cpp`, `http_app.cpp`):
  - `MapCache` hashes `OccupancyGrid` bytes (not sequence numbers, which increment on identical SLAM republishes and break 304s) and computes `CropBounds` on the `/map` subscriber thread (~1 Hz), deferring PNG encoding to `RenderPng()` under a separate `encode_lock_` so `/api/map` metadata queries never block on PNG compression (~370 ms combined on 1200×1200 grids).
  - `IMWRITE_PNG_COMPRESSION = 0` is used because traffic is loopback-only; disabling zlib cut 1000×1000 PNG encode time from **62 ms to 18 ms**.
  - `BuildOccupancyGrayTable()` precomputes `int8_t -> uint8_t` grayscale mapping at compile time.
  - `/api/map.png` sets `Cache-Control: no-cache` (not `no-store`, which disables `If-None-Match`) and shares `std::shared_ptr<const std::string>` across 304/200 responses. `EtagMatches` implements RFC 9110 weak comparison and accepts unquoted legacy ETags.
- **Static Asset Cache** (`http_support.hpp`, `http_support.cpp`): Caches up to 64 files in memory keyed by `(mtime, size)` and uses `lexically_normal()` (rather than `weakly_canonical()`) so `colcon build --symlink-install` symlinks into the source tree are not rejected with 404.
- **Vision Streaming & Idle Suspend** (`vision_listener.cpp`, `vision_cache.cpp`, `vision_routes.cpp`):
  - `VisionCache` stores cloned BGR frames and lazily encodes JPEG in `Latest()` outside `mutex_`.
  - After `kIdleSuspendTimeout` (`10 s`) with no `/api/vision*` hits, `VisionListener` drops its `detection_image` (921 KB/frame) and `detections` subscriptions on the executor timer thread.
  - `VisionListener` uses `SensorDataQoS()` (`best_effort`, depth 1) because `reliable` QoS on 921 KB frames stalled publisher ACKs (9 Hz / 24 s stale).
- **ROS 2 Executor Isolation & Quirks** (`umeonigiri_webnav_server.cpp`, `map_listener.cpp`, `mode_worker.cpp`, `nav_worker.cpp`, `umeonigiri_webnav.launch.py`):
  - `MapListener` and `VisionListener` share a `SingleThreadedExecutor`; `ModeWorker` and `ParamWorker` each run their own `SingleThreadedExecutor` thread; `NavWorker` owns its node and spins via `spin_until_future_complete`.
  - `cv::setNumThreads(1)` prevents PNG/JPEG encoding from spawning threads onto RK3588 A76 big cores.
  - `umeonigiri_webnav.launch.py` omits `name` because setting it injects `__node:=` and renames all three nodes in the process.
  - `MapListener` subscribes to both `/tf` and `/tf_static` (`TRANSIENT_LOCAL`) and treats `0x0` grids (briefly emitted by `slam_toolbox`) as no map to avoid `NaN` transforms.
  - `ModeWorker::SaveMap()` passes a raw path without `file://` and forces `image_format = "png"` (the environment's ImageMagick lacks a PGM encode delegate). `SetInitialPose()` publishes 10 times over 0.5 s so AMCL receives the pose after a mode switch.
- **Web UI Polling & Input Validation** (`app.js`, `vision_panel.js`, `http_app.cpp`):
  - Pose/nav status poll at 10 Hz, vision JSON at 2 Hz, map metadata at 0.5 Hz (each guarded against overlapping requests).
  - `vision_panel.js` attaches the MJPEG `<img>` only after `window` `load` so the endless stream does not block `load`, and appends a timestamp query param on reconnect.
  - `ToDouble()` rejects `NaN`, `Inf`, hex floats, and partial numeric strings because non-finite goals cause the Nav2 controller loop period to become `inf`.

---

## 3. Serial Bridge, Kinematics, LiDAR, Autonomy & MoveIt

### `umeonigiri_serial_bridge`
- **Serial I/O & Frame Batching** (`serial_io.hpp`, `serial_link.cpp`): Fixed-size blocking `read(size)` caused multi-frame batching (measured p95 latency 39.7 ms). `SerialIo::Read` waits for ≥1 byte and immediately drains `GetNumberOfBytesAvailable()` with a 1 ms timeout. `control_modem_lines=false` supports virtual PTYs without DTR/RTS.
- **ESP32 Auto-Program Lines**: `DTR` -> `IO0` (deasserted on open to avoid ROM bootloader); `RTS` -> `EN` (active-LOW reset).
- **Broken Link Quarantine** (`bridge_core.cpp`): `libserial` 1.0.0's `~SerialPort()` is `noexcept` yet throws after a USB hangup, causing `std::terminate`. Failed links are moved into a process-lifetime quarantine list (`QuarantinedLinks()`) instead of being destroyed, and all serial calls run inside `RunSerialOp()`.
- **Stream Parsing & CPU** (`stream_parser.hpp`, `serial_bridge_node.cpp`): `StreamFrameParser` uses an `O(1)` read cursor + periodic compaction; `kRxTimeoutMs = 20` avoids 100% idle CPU spin while waking on byte arrival.
- **Protocol & Watchdog** (`frames.cpp`, `bridge_core.cpp`, `comm_check.hpp`):
  - Firmware headers (`meister_protocol.h`, `hal/generated_config.h`) are included directly to avoid duplicate definitions.
  - `EncodeArm` clamps to `kMinArmAngle`/`kMaxArmAngle` to prevent `int16` wrap-around. Arm commands are not zeroed on watchdog timeout because `CMD_ARM_ANGLE` is an absolute position target.
  - `RunCommCheck` pulses `RTS` (`--reset`) after verifying `err_flag` because ESP32 `rxErrorCount_` latches until reboot. `LostFrames()` sums decoded bytes across `FB_STATE`, `FB_IMU`, and `FB_ERROR` so 20 Hz `FB_IMU` frames are not miscounted as lost `FB_STATE` frames.
- **6W 4WS Kinematics & Odometry** (`kinematics.cpp`, `ackermann_imu_odometry.hpp`):
  - Nominal no-load max speed `0.28 m/s` comes from LA8308 KV90 / 12 V / 20:1 / φ100 mm (`0.283 m/s` theoretical). Rounding uses `std::nearbyint` to match Python `round()`.
  - 6W 4WS Ackermann models steerable front/rear wheels at `x = ±L/2` and fixed center wheels at `x = 0`, clamping `|R| >= half_w + 0.05` and uniformly scaling all 6 wheels when the outer wheel hits `max_linear_vel_mps`.
  - Default IMU fusion uses differential angular velocity (`imu_use_differential_yaw=true`) gated by `imu_max_jump_rad_per_s` and `imu_max_innovation_rad_per_s` to reject BNO055 magnetic/recalibration jumps, leaving long-term drift correction to 10 Hz LiDAR SLAM.
  - Pose integration uses exact circular-arc `sinc(dyaw/2)` (with Taylor expansion near 0) and scales `/odom` covariance by `4.0` during open-loop fallback.

### `umeonigiri_autonomy`, `umeonigiri_lidar` & `umeonigiri_moveit_config`
- **Single-Owner `map->odom` Switching** (`nav_mode_manager_main.cpp`): Uses direct `/change_state` calls rather than `nav2_lifecycle_manager` (whose bonds self-terminate on deactivation), deactivating the previous owner before activating the next. Reactivating `slam_toolbox` preserves its pose graph. Runs on `MultiThreadedExecutor` with a dedicated client callback group (never call `spin_some()`).
- **Nav2 & Gazebo Tuning**:
  - BT `server_timeout` was raised above Nav2's 20 ms default to prevent false ack timeouts under CPU load (5/8 failures).
  - `real_nav2_params.yaml` uses non-holonomic Ackermann MPPI (`batch_size=600`, `time_steps=32`, 12 Hz controller, 20 Hz local costmap, Reeds-Shepp Hybrid-A*, no `spin` recovery) and `HuberLoss` in `slam_toolbox`.
  - `mppi_overlay.yaml` keeps `footprint_clearing_enabled: false` because base costmaps use `robot_radius` (setting `true` fails `configure`).
  - `map_generator.cpp` is compiled with `-ffp-contract=off` so FMA contraction does not shift half-cell boundary rounding by 136 cells vs. the golden `nav_world.pgm`.
  - `worlds.yaml` maps SDF files to `<world name="...">` because mismatches silently stall `/world/<name>/clock` and all `use_sim_time` nodes.
- **LiDAR (`umeonigiri_lidar`)**: `d500_node.cpp` uses a blocking `poll()` RX thread instead of 500 Hz polling; `scan_processor.hpp` projects ranges via `Ry(pitch) Rx(roll)` and rejects scans exceeding `max_tilt_rad` with `+inf` to protect 2D SLAM maps.
- **MoveIt (`umeonigiri_moveit_config`)**: `position_only_ik: true` is required for the 4-DOF arm (`virtual_joint1..4`) because 6-DOF pose IK over-constrains KDL and times out; TOTG resampling (`50 ms`) and `controller_manager` (`50 Hz`) match the servo rate and halve RK3588 CPU/DDS load.

---

## 4. Firmware (`foc_rover`, `m5stack_imu`, `main_board`)

### `foc_rover` (MKS ESP32 FOC V2.0 + LA8308 90KV @ 12 V, BLDC / SimpleFOC)
- **Power & Current Sense**: Board is rated for **12 A total / ~6 A per channel** (with cooling) on **12–24 V**; rover builds target **12 V** only (LA8308 90KV). Current sense uses **10 mΩ shunts** at **50× gain** (**6.6 A** ADC full scale), recovering Phase C via `ia + ib + ic = 0`.
  - Unified `foc_rover` v0.4.0 (`foc_test` merged 2026-12-02, hardened for <6 A & anti-desync): 4.0 A user cap (1.0 A default), 5.0 A / 50 ms closed-loop OC, 5.6 A / 5 ms hard sub-6 A trip, 8.0 A / 100 ms combined M0+M1 guard, 3.5 A / 100 ms open-loop OC, dynamic Vq limit (`min(10.5, |rps|*0.75+2.2)` V), `driver.voltage_limit = 11.0 V` (EG2133 bootstrap margin), SVPWM + `motion_downsample = 4` + `LPF_velocity.Tf = 10 ms`, 12 rps cap with 25 rad/s² ramp, non-blocking UART RX/TX, AS5600 `0x0B` magnet check, and `|Id| > 2.5 A / 150 ms` `DESYNC` latch.
  - **2026-11-09 Bench Measurements (LA8308 KV90)**: 0.30 V drew 2.13 A (confirming 0.14 Ω path vs. 0.186 Ω line-to-line vendor spec). No-load 12 V speed plateau was ~830 rpm (~13.8 rps / ~87 rad/s).
- **20 Pole Pairs (40 Magnets)**: Confirmed across two ODrive community threads and working ODrive configs ([1](https://discourse.odriverobotics.com/t/callibration-issue-when-motor-magnets-arent-alligned-with-coils/8806), [2](https://discourse.odriverobotics.com/t/odrive-s1-motor-calibration-error/11326), [3](https://github.com/AtomsClark/Integrated-Cycloidal-Robotic-Actuator/blob/main/firmware/odrivetool-session.md)). `7` is an old 5010 placeholder and must not be used (`initFOC() == 1` does not verify pole pairs).
- **Shared Gate & Safety**: `M0`/`M1` share active-high **GPIO12** (`ENABLE`). `beginDrivers()` must run for both channels before `motor_.init()`; `FocGuard` (10 ms timer ISR, 500 ms timeout) clears `GPIO.out_w1tc` directly if the loop stalls and must be disarmed before blocking `calibrate()` / `initFOC()`.
- **SimpleFOC 2.2.1 & AS5600 Quirks**:
  - `AS5600` `CONF` (`0x07`) is volatile and resets on power-up; fast mode (`0x03`) must be written via read-modify-write *before* `sensor_.init()`. A NACK marks the sensor absent.
  - `initFOC()` skips alignment unless `zero_electric_angle` and `sensor_direction` are both reset to `NOT_SET`.
  - In SimpleFOC 2.2.1 velocity mode, `PID_velocity.limit` bounds $I_q$, so it must be updated alongside `current_limit`; `resetVelocityPid()` reconstructs `PIDController` because 2.2.1 has no reset method.
  - `foc_limits.h` intentionally avoids Arduino headers so console, drive, and native tests share one definition.
  - `platformio.ini` omits `upload_port` from `[common]` because each of the 3 boards needs its own port.

### `m5stack_imu` (M5Stack Tab5 BMI270)
- `m5stack-tab5-p4` pins `framework-arduinoespressif32@3.3.9` (2.x fails `FRAMEWORK_DIR` resolution).
- Yaw integration uses microsecond timestamps (`data.usec`), 1.0 s `dt` cap, first-order LPFs (`alpha = 0.35` gyro, `0.15` accel), complementary tilt (`alpha = 0.96`), and `double` trapezoidal integration.
- ZUPT compares **bias-subtracted** gyro rates against `2.0 deg/s`. `TxTask` is pinned to core 0 for 50 Hz serial frames (`0xA5 0x84`, 22 B) independent of 30 Hz UI updates.

### `main_board` (ESP32-WROOM-32)
- **Pin & UART Allocation**: Protocol uses `Serial2` (GPIO16/17) in production (`MSTE_UART_BACKEND_USB0=1` switches to `UART0` and disables `MSTE_LOG`). `BNO055` I2C uses GPIO25/26; bus `Serial1` moved to TX27/RX13. `GPIO12` (`MSTE_GRIPPER_PIN`) is an ESP32 strapping pin and should be reassigned on production hardware. 11 of 16 LEDC channels are used (6 steer + 4 arm + 1 gripper).
- **Protocol & Kinematics**: Binary fixed-length framing was chosen over JSON for deterministic parsing. Twist-to-wheel kinematics runs on ESP32 (`D1`) with bogie lock positions tabled (`D3`); `kinematics::Solve()` rejects `vy != 0` with `kLateralUnsupported`.
- **Feetech Bus**: Frame `[0xFF, 0xFF, id, length, instr/err, params..., checksum]` where `checksum = ~(sum(buf[2..total-2])) & 0xFF`; `WRITE` (`0x03`) omits parameter length. Half-duplex reads are chunked (`MSTE_BUS_READ_CHUNK = 2`) per 100 Hz cycle to avoid 25–40 ms stalls across 9 servos.
- **BNO055 Register Map (Pending Datasheet v1.4 Verification)**:
  - `CHIP_ID=0x00` (`0xA0`), `EULER_H_L=0x1A` (LSB 1/16°, converted to 0.1° via `(heading * 5 + 4) / 8`), `CALIB_STAT=0x35`, `OPR_MODE=0x3D` (`CONFIG=0x00`, `NDOF=0x0C`), `PWR_MODE=0x3E` (`NORMAL=0x00`), `SYS_TRIG=0x3F` (`RST=0x20`), `PAGE_ID=0x07` (`0`). Reset wait 650 ms, NDOF switch wait 30 ms; bails immediately on reset NACK.

---

## 5. Launch Scripts, Tooling & Android

- **Gazebo / GPU / Simulation (`launch.sh`)**:
  - On NVIDIA hosts, `__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json` is required for `gz sim` LiDAR rendering (otherwise `/scan` silently stops). Do not set it on non-NVIDIA hosts.
  - On ARM Mali (RK3588), Panfrost only exposes GL 3.3 while Ogre2 SSBOs need GL 4.3+, causing LiDAR to output `0.1 m`; `llvmpipe` (GL 4.5) is required.
  - Gazebo GUI uses ~144% and RViz ~111% of a CPU core under `llvmpipe` (2026-12-29 実測, step 4ms). 旧記録の ~66% / ~34%（`5fd7f2d4:docs/bench/2026-11-20-cpu-analysis.md`）も当時 llvmpipe の GL コンテキストでの実測だが、step 1ms・RTF≈0.2 の条件で GUI/RViz を切ったときの節約量であり、2026-12-29 の絶対使用率とは条件が異なる。Under software GL both default to off (`MEISTER_GUI=1` / `MEISTER_RVIZ=1` opt in). Under `llvmpipe`, `lite` (360 pts @ 5 Hz, 320×240) reached ~0.92 RTF in `maze` (2026-12-28); the 2026-12-29 default was arm_camera-limited at RTF 0.55–0.65 (640×360 / 6 Hz, 2 Hz gave 0.82–0.89).
- **RK3588 Core Pinning (`scripts/launch_vision.sh`)**: Pins inference to Cortex-A76 big cores (`4-7`) and camera capture/conversion to Cortex-A55 LITTLE cores (`0-3`) because inference on LITTLE cores is ~4× slower.
- **`tools/gen_config.py`**: PC-side ROS C++ nodes include `generated_config.h` and `meister_protocol.h` directly since 2026-10-05; `generated_config.py` was removed.
- **`tools/fastsam/fastsam_stream.cc`**: Decouples 25 fps capture/publish from ~180 ms (~5.5 fps) FastSAM-x NPU inference.
- **`tools/voice_cmd_proto/fetch_assets.sh`**: `whisper-base` (~73 MB, default) vs. `whisper-tiny` (~41 MB); downloaded assets under `assets/` are gitignored.
- **`android/meister-vision/` & `android/meister-skeleton/`**:
  - Target device: OPPO A5 2020 (Snapdragon 665, `arm64-v8a`, assumed Android 10 / API 29).
  - `android/meister-vision/` requires the full `onnxruntime-android` AAR (mobile build fails with `ORT_INVALID_ARGUMENT`) and uses a `0.5` confidence threshold to suppress false `person` detections.
  - `android/meister-skeleton/` fetches `hand_landmarker.task` (`float16/latest`), uses `VIDEO` mode at `320×240` (internal input 256 px), and JPEG quality `80` to target 25 fps on Snapdragon 665.
