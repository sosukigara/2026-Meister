# Pitfalls and Lessons Learned — Meister

> Based on mistakes actually encountered in past sessions. For design and conventions, see [docs/architecture.md](architecture.md) and [docs/coding-standards.md](coding-standards.md).

## Table of Contents

- [P1. Never Fill In Unobtained Values from Memory (R4)](#p1-never-fill-in-unobtained-values-from-memory-r4)
- [P2. Verify Applied Changes Whenever an Edit Fails or Is Rejected (R5)](#p2-verify-applied-changes-whenever-an-edit-fails-or-is-rejected-r5)
- [P3. Run One Full Review Pass Before Pushing (R6)](#p3-run-one-full-review-pass-before-pushing-r6)
- [P4. Centralize Breaking Changes in One Config Before Landing Them (R7)](#p4-centralize-breaking-changes-in-one-config-before-landing-them-r7)
- [P5. Do Not Rely on Static Initialization Order (R11)](#p5-do-not-rely-on-static-initialization-order-r11)
- [P6. Never Mark Unverified Items as "No Issues" (R10)](#p6-never-mark-unverified-items-as-no-issues-r10)
- [P7. Split Commits into Reviewable Units (R12)](#p7-split-commits-into-reviewable-units-r12)
- [P8. Environment-Specific Behavior](#p8-environment-specific-behavior)
- [P9. Protocol Sync Pitfalls](#p9-protocol-sync-pitfalls)
- [P10. Unverified Values (Not Filled In by Guesswork)](#p10-unverified-values-not-filled-in-by-guesswork)
- [P11. Mojibake Scan Pitfalls](#p11-mojibake-scan-pitfalls)
- [P12. ROS 2 Node Name and Subscription Pitfalls (Measured 2026-11-11)](#p12-ros-2-node-name-and-subscription-pitfalls-measured-2026-11-11)
- [P13. Machines Where Gazebo LiDAR Breaks and Workarounds (Measured 2026-11-20)](#p13-machines-where-gazebo-lidar-breaks-and-workarounds-measured-2026-11-20)
- [P14. Vision Rate Is Bounded by the Camera (Measured 2026-11-20)](#p14-vision-rate-is-bounded-by-the-camera-measured-2026-11-20)
- [P15. AMCL Fails to Initialize in Simulation (Measured 2026-11-20)](#p15-amcl-fails-to-initialize-in-simulation-measured-2026-11-20)
- [P16. Blocking HTTP Handlers for Seconds Freezes the Entire UI (Measured 2026-11-20)](#p16-blocking-http-handlers-for-seconds-freezes-the-entire-ui-measured-2026-11-20)
- [P17. Default `httplib` Settings Add 40 ms Latency After the First Request on a Connection (Measured 2026-11-20)](#p17-default-httplib-settings-add-40-ms-latency-after-the-first-request-on-a-connection-measured-2026-11-20)
- [P18. `nav_mode_manager` Crashes on Startup and `/map` Never Appears (Measured 2026-11-20)](#p18-nav_mode_manager-crashes-on-startup-and-map-never-appears-measured-2026-11-20)
- [P19. Simulation Vision Crashes on Default NPU Backend (Measured 2026-11-22)](#p19-simulation-vision-crashes-on-default-npu-backend-measured-2026-11-22)
- [P20. Three Common Pitfalls in the Web UI Parameter API (Measured 2026-11-22)](#p20-three-common-pitfalls-in-the-web-ui-parameter-api-measured-2026-11-22)
- [P21. Saved Maps Are Written to `install/`, Not the Source Tree (Measured 2026-11-22)](#p21-saved-maps-are-written-to-install-not-the-source-tree-measured-2026-11-22)
- [P22. Pitfalls for Achieving 30 fps in Simulation (Measured 2026-11-25)](#p22-pitfalls-for-achieving-30-fps-in-simulation-measured-2026-11-25)
- [P23. Work in a Worktree, Merge, Then Push (R13)](#p23-work-in-a-worktree-merge-then-push-r13)

## P1. Never Fill In Unobtained Values from Memory (R4)

- `pip` **works**. The official SDK was retrieved via `pip download --no-deps feetech-servo-sdk`.
- **Run** obtained primary sources to capture golden outputs. Reading source code alone caused a 1-byte off-by-one misunderstanding of the `LENGTH` field definition.
- Use unreachable sentinel values (such as `0xFF`) for unobtained items, and gate `WRITE` commands while `kRegisterMapVerified = false`.
- Cross-check verified items against the golden byte sequences at the top of the file.
- **Beyond isolation, provide a fail-closed path until verified** (extension of R4): like `kGeometryNotFilled` in `kinematics.cpp`, `Solve()` must fail and emit no commands until geometry is populated.
- Reason: Writing code with guessed values lets all 3 `comm_check` steps pass while driving the wrong wiring. "Communication works" does not mean "mechanics work." Past incidents include `kGripperPin = 0`, wrong pin numbers, and changing `axes.arm` from 4 to 2, which broke existing paths.

## P2. Verify Applied Changes Whenever an Edit Fails or Is Rejected (R5)

- Bundling multiple PUTs in a single edit call caused the **entire call to be rejected** when one line-number anchor was "not visible."
- Whenever an edit tool rejects a call, assume **even the PUTs that looked valid were not applied**.
- Before reporting completion, check with `git diff` or `grep -n` that **the target lines actually changed**.
- Rewriting the whole file is safer than stacking individual PUTs (line-number remapping caused adjacent-line duplication 3 times).

## P3. Run One Full Review Pass Before Pushing (R6)

- Passing a build is not the gate.
- Conditional compilation branches can break silently while the default build stays green. Run all 4 build variants ([docs/commands.md](commands.md) §6).
- Do not commit until hardware `comm_check` passes all 3 steps.
- Write review criteria with `file:line` references into `.omo/session-work/REVIEW.md` and record verdicts there so context compaction does not interrupt the review.

## P4. Centralize Breaking Changes in One Config Before Landing Them (R7)

- Changing protocol axis counts breaks C++, Python, Unity, pytest, docs, and the hardware link simultaneously.
- Derive axis counts from constants in `meister_config.h` so hardware confirmation requires changing only one place.
- **Never break what already works just to push forward.** Align breaking changes across C++, Python, verification tools, tests, and hardware in a single commit. Pushing mid-way leaves `origin/main` in a state where interoperability between components is unclear.

## P5. Do Not Rely on Static Initialization Order (R11)

- Within a single translation unit, globals are constructed in declaration order, but **across translation units, static initialization order is unspecified**.
- `static Gripper gripper(gripperServoChannel)` can capture an unconstructed channel by reference. It compiles and passes `pio test`, only to **fail on real hardware**.
- Mitigation: Eliminate static globals and construct an aggregate in one place inside `setup()`.

## P6. Never Mark Unverified Items as "No Issues" (R10)

- Write **`✗ Unverified`** for any item that could not be checked during review — never write "no issues."
- Distinguish 4 states: confirmed from primary source / measured / needs verification / `✗ Unverified`.

## P7. Split Commits into Reviewable Units (R12)

- Never bundle a >1,000-line refactor + new HAL + protocol change + docs into one commit.
- Recommended order: pure refactor → feature addition → docs/rules. Pass the hardware gate before committing a pure refactor.

## P8. Environment-Specific Behavior

- **VPN environment**: `launch:143` sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (replacing deprecated `ROS_LOCALHOST_ONLY=1`) for child processes only; separate terminal `ros2` CLI sessions do not inherit it.
- **`upload_port`**: Pinned by-id in `platformio.ini` to prevent `pio run -t upload` from flashing an attached M5Stack ESP32-P4 (`/dev/ttyACM0`) by mistake. Update this when flashing a different ESP32 unit.
- **GPIO12 is a strapping pin**: Avoid using it for PWM servos (gripper has already been migrated to STS3235 bus ID 8 with `gripper_pwm: -1`).

## P9. Protocol Sync Pitfalls

- PC-side C++ (`umeonigiri_serial_bridge`) compiles `firmware/main_board/src/meister_protocol.cpp` directly, guaranteeing **byte-for-byte** parity with `meister_protocol.h`.
- Update `ros/config/meister_robot.yaml`, regenerate `hal/generated_config.h` via `tools/gen_config.py`, and update both firmware (`test_protocol.cpp`) and ROS 2 unit tests when changing axis counts.
- Protocol v2 axis counts (`steering 4ch` matching 4 physical STS3235 steering servos / `arm 4ch` / `gripper 1ch` / `rocker 4ch`) are generated from `ros/config/meister_robot.yaml` into `hal/generated_config.h`.

## P10. Unverified Values (Not Filled In by Guesswork)

- `MSTE_BUS_RESP_TIMEOUT_US = 3000 µs` (timing margin to verify on physical bus)
- `MSTE_BUS_INTER_FRAME_GAP_US = 200 µs` (timing margin to verify on physical bus)
- `reg::kStepsPerRev = 4096` (confirmed from STS3235 datasheet: 360°/4096 = 0.088°/step)
- `reg::eprom::*` / `reg::sram::*` addresses (verified for FEETECH STS3235 12V; `kRegisterMapVerified = true`)

All bus servos (steering IDs 1–4, arm J1/J3/J4 IDs 5–7, gripper ID 8) are unified on **FEETECH STS3235 12V** (`MSTE_ENABLE_BUS_SERVO = 1`). Never reuse values across unrelated servo models without verifying the datasheet.

## P11. Mojibake Scan Pitfalls

- Restrict the scan to 3 patterns: (1) non-ASCII text immediately followed by 3+ ASCII letters, (2) Hangul, and (3) `U+FFFD`.
- Scanning the full CJK range `[\x{4E00}-\x{9FFF}]` flags valid CJK characters (which previously wiped out valid text in `umeonigiri_webnav`).

## P12. ROS 2 Node Name and Subscription Pitfalls (Measured 2026-11-11)

- Passing `name='X'` to `Node(...)` in launch files expands to `-r __node:=X`, **overriding explicit names** of manually created nodes inside the process. On a multi-node executable (`umeonigiri_webnav_server` with map/vision/commander), setting `name` registers all 3 nodes under the same name, causing `ros2 node info` to report "3 nodes with the exact name." Fix: omit `name` in launch files for multi-node executables (`umeonigiri_webnav.launch.py`).
- Discarding the return value of `create_subscription` destroys the subscription in Jazzy (assuming "Node retains it" is false). Proven with `vision_listener` (stored as member, alive) vs `map_listener` (discarded, dead). Always store subscriptions as members.
- Without an odom publisher on hardware, SLAM's message filter drops all `/scan` messages (`discarding message because the queue is full`). Fix: static `odom->base_footprint` in `real_robot.launch.py` (assumes stationary; SLAM's `map->odom` corrects drift). Replace once ESP32 odom is ready.
- Never use a fixed-delay `activate` for SLAM in hardware launch files. If it runs before `configure`, both exit 1 and SLAM stays stuck in `unconfigured`. Trigger via `OnStateTransition(inactive)` as in `slam.launch.py`.

## P13. Machines Where Gazebo LiDAR Breaks and Workarounds (Measured 2026-11-20)

- Symptom: All `/scan` points read a **constant 0.092–0.130 m** regardless of obstacles. `/map` stalls at a dozen cells, `/pose` never publishes, and goals fail with `Goal Coordinates ... outside bounds`. **`ros2 topic hz /scan` looks normal**, so never judge by rate alone — inspect `ranges`.
- Cause: Mali-G610 (Panfrost) on this machine only exposes **GL 3.3**, whereas Ogre2 shaders require **GL 4.3+** for SSBOs. `~/.gz/rendering/ogre2.log` logs `error: Too many vertex shader storage blocks (1/0)` and the depth buffer breaks.
- **Workaround (effective, measured)**: Switch to software rendering, which provides GL 4.5:
  ```bash
  LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe ./launch --sim maze
  ```
  `./launch` and `./scripts/launch_arm_gasp.sh` select `software` by default on aarch64/arm64 (including Orange Pi 5 Max, even with `DISPLAY=:0` and `/dev/dri`); hardware GL is opt-in with `MEISTER_GL=hardware` only on a GL 4.3+ capable stack. Re-measured 2026-12-28: Panfrost hardware mode rendered corrupted camera images (red/yellow artifact) and `/scan` self-returns at ~0.36–0.47 m, collapsing the SLAM map to ~0.9×0.9 m and failing Nav2 planning; llvmpipe restored 360/360 scan points at 2.0–5.5 m, a 7.9×7.9 m map, and a 1.0 m goal succeeded in ~19 s.
- Switching to CPU ray LiDAR (`type="lidar"` / `type="ray"`) **does not work**: gz-sim 8 produces 0 points with CPU ray LiDAR (measured).
- Vulkan (`--render-engine-api-backend vulkan`) is also unusable: no ICD is present and `mesa-vulkan-drivers` does not include `lavapipe`.
- Software rendering is heavy, so pair it with `sensor_profile:=lite` (LiDAR 360 pts/5 Hz, camera 320×240/5 Hz; the launch-file default is `full`, while `./launch` passes `lite` unless `MEISTER_SIM_PROFILE=full`). RTF is 0.89 in `maze` and ~0.2 in `warehouse` due to heavy meshes.
- Compare CPU by integrating `utime+stime` from `/proc/<pid>/stat` over a fixed window (`top` instantaneous values fluctuate). Do not extrapolate simulation CPU figures to hardware, as `/clock` volume inflates node CPU usage.

## P14. Vision Rate Is Bounded by the Camera (Measured 2026-11-20)

- Making the detector lighter **will not increase the rate on a camera outputting 1–11 Hz**. Check `ros2 topic hz /camera/image_raw` and `v4l2-ctl --list-formats-ext` first.
- Cameras supporting **YUYV only with no exposure control** lock onto long exposure in low light and **drop to 1 Hz**. Lowering resolution does not help (measured).
- MJPEG-capable cameras hit 14.8 Hz at 640×480 with `pixel_format` (default MJPEG). On YUYV-only cameras, requesting `CAP_PROP_FOURCC` leaves it at YUYV, which is expected.
- To check if detection keeps up with the camera, compare `record_detections.py` frame counts against `ros2 topic hz /camera/image_raw` (matching counts mean zero drops).

## P15. AMCL Fails to Initialize in Simulation (Measured 2026-11-20)

- Symptom: Switching `/api/mode` to `localization` keeps logging `AMCL cannot publish a pose or update the transform. Please set the initial pose...` and `/api/nav` fails immediately.
- Cause: In-process nodes in `umeonigiri_webnav_server` lacked `use_sim_time`, stamping `/api/initialpose` with wall-clock time. Logs showed sim-time skew such as `Requested time 14.900 but the earliest data is at time 69.160`. AMCL's message filter never matched, so `map→odom` was never published.
- Fix: Added `use_sim_time` to `umeonigiri_webnav.launch.py`, passed as `true` from `mapping_nav.launch.py` (hardware defaults to `false`). CLI parameter overrides apply to all nodes in a multi-node executable.
- **Second trap**: Even with `use_sim_time` fixed, `SetInitialPose` only **published `/api/initialpose` once**. If AMCL's subscription wasn't ready right after mode switch, the message was dropped and AMCL stayed stuck (reproduced: passed on `lite`, failed on `full` = timing-dependent). Fixed in `mode_worker.cpp` to publish 10 times over 0.5 s.
- Verification: After switching, `/api/pose` should return near the configured coordinates. If `-4.0, -4.0` is returned **verbatim**, initialization failed (AMCL has not corrected it).

## P16. Blocking HTTP Handlers for Seconds Freezes the Entire UI (Measured 2026-11-20)

- Symptom: After leaving the Web UI open for ~30 s, both `/api/map` and `/api/pose` **timed out**. All 25 server threads were stuck in `futex_wait`, and the browser saw 13 consecutive `/api/mode` failures at 4999 ms (`AbortSignal` cap).
- Cause: `/api/mode` **created a new client on every call to discover `get_mode`**. In configurations without `nav_mode_manager`, each request burned 2 s discovery + 3 s wait = 5 s. Because the UI polls every 2 s, the queue grew until all 8 worker threads were blocked, stalling unrelated requests (`httplib` uses 1 thread per connection).
- Fix: (1) Mode query checks `service_is_ready()` only and returns `unknown` immediately if absent. (2) `ModeWorker` (handling `get_mode`, `switch_to_localization`, `map_saver`, `/initialpose`) runs **continuously on a dedicated executor thread**; HTTP handlers only call `future.wait_for(limit)` without spinning. (3) Added a `polling` flag in the UI to prevent overlapping mode requests (already done for map, pose, and vision).
- Verification: 40 concurrent `/api/mode` requests all returned in 137 ms, and the subsequent `/api/map` took 1 ms.
- Lesson: **Never put multi-second "wait if not found" logic inside a polled API.** Reserve waits for user-triggered actions (mode switch, map save).

## P17. Default `httplib` Settings Add 40 ms Latency After the First Request on a Connection (Measured 2026-11-20)

- Symptom: Polled API p50 was 42 ms, easy to miss because `curl` (new connection each time) took 0.7 ms. A Python keep-alive client saw **42 ms on 4 out of 5 requests**, with only the 5th (`Connection: close`) fast.
- Cause: `cpp-httplib` 0.14.3 defaults `CPPHTTPLIB_TCP_NODELAY` to false. Writing headers and body in separate `send` calls triggers Nagle + delayed ACK (40 ms stall). `CPPHTTPLIB_KEEPALIVE_MAX_COUNT` also defaults to 5, tearing down TCP every 5 requests.
- Fix: Call `Server::set_tcp_nodelay(true)`, `set_keep_alive_max_count(1000)`, and `set_keep_alive_timeout(10)` (`ConfigureServer` in `http_app.cpp`). All are runtime APIs, so they work with the distro shared library.
- Measured: Over 200 consecutive requests on one connection, p50 dropped 42.6 ms → 0.44 ms (`/app.js` 42.2 ms → 1.3 ms). `Keep-Alive: timeout=10, max=1000` held across 12 consecutive requests without closing.
- Note: `CPPHTTPLIB_LISTEN_BACKLOG` **is a compile-time macro and has no effect** because `libcpp-httplib` here is a prebuilt shared library with `listen_internal()` baked in. Changing the listen backlog requires building from source.

## P18. `nav_mode_manager` Crashes on Startup and `/map` Never Appears (Measured 2026-11-20)

- Symptom: Launching simulation crashes `nav_mode_manager` with `Node '/nav_mode_manager' has already been added to an executor.` (`abort`, `exit code -6`). With mode management dead, `slam_toolbox` is never configured, the Web UI stays on "Waiting for map", and Nav2 `global_costmap` spams `Received map message is malformed`.
- Cause: The service discovery loop in `ApplyTransition()` called `rclcpp::spin_some(shared_from_this())`. Because `main()` already attaches the node to a `MultiThreadedExecutor`, `spin_some`'s internal `executor.add_node()` throws. Whenever `/slam_toolbox/change_state` isn't visible yet at the 2 s bringup mark, it hits this path (startup race).
- Fix: Removed the discovery loop and switched to `wait_for_service()`, letting the `MultiThreadedExecutor` threads handle discovery.
- Lesson: **Never call `spin_some` on a Node already attached to an executor.** `spin_some` creates a temporary executor and calls `add_node`, triggering a duplicate-registration exception (also removed from webnav's `ModeWorker`).
- Verification: In `maze`, crashed 1/1 before the fix and 0/1 after, returning `/api/mode` = `mapping` and `/api/map` from `slam_toolbox` (e.g., 71×69, origin `-4.93/-4.91`). Did not crash in `empty` even before the fix, confirming a startup race. `[NEEDS VERIFICATION]` Multi-run startup statistics after the fix have not yet been collected.

## P19. Simulation Vision Crashes on Default NPU Backend (Measured 2026-11-22)

- Symptom: `./launch --sim maze` launches, but `/detections` never publishes. Logs show `yolo_grasp_node ... exit code 1` and `Cannot read RKNN model: .../models/yolov8n-zoo.rknn`.
- Cause: `mapping_nav.launch.py` included `pc_vision.launch.py` with no arguments, selecting the hardware default `backend:=npu`. The NPU binary (`yolo_grasp`) opens `/dev/video0` directly via V4L2 and cannot read Gazebo's `/camera/image_raw` topic. Moreover, `*.rknn` is gitignored, so fresh clones and worktrees lack the model.
- Fix: Explicitly pass `backend:=onnx`, `use_pc_camera:=false`, and `model_path:=.../yolov8n-320.onnx` in simulation. When the ONNX model is missing, skip launching the detector and log only `ros2 run umeonigiri_vision download_model` (avoiding crashing processes).
- Thread count: Running ONNX with 4 threads contends with `gz` (`llvmpipe`) for CPU. In `maze`/`lite`/320, measured RTF was 0.828 (no vision) → 0.641 (4 threads) → 0.680 (2 threads). With 2 threads, detection still tracks at 3.8 Hz (camera 4.4 Hz) while detector CPU drops 1.03 → 0.55 cores.
- Verification: `detection_node` loads the model, subscribes to `/camera/image_raw`, publishes `/detections` at 3.7–3.8 Hz, and the Web UI vision monitor displays 320×240 (measured).

## P20. Three Common Pitfalls in the Web UI Parameter API (Measured 2026-11-22)

- **Route order**: `httplib` matches routes in registration order. Registering `/api/params` after the `/.*` static handler causes the static handler to intercept it with 404. Register it alongside `RegisterVisionRoutes` in `RegisterRoutes`.
- **Node list API**: `rclcpp::Node::get_node_names_and_namespaces()` does not exist in Jazzy; use `get_node_names()`. Filter out internal graph nodes (`/_ros2cli_daemon_*`, `/launch_ros_*`, `/transform_listener_impl_*`, `*_rclcpp_node`) from the UI selector.
- **Do not infer types from UI JSON**: Fetch the existing `ParameterValue.type` via `/get_parameters` before setting and convert to that type. Passing raw JSON types to `SetParameters` turns intended `double` values into `integer`.
- Threading: Because calls arrive from HTTP, run on a dedicated executor like `ModeWorker` without `spin_some`. Cap discovery with `wait_for_service(200ms)` and responses with `future.wait_for(2s)`.
- Verification: Changed `FollowPath.desired_linear_vel` from 0.5 → 0.7 via Web UI; `ros2 param get` returned 0.7 and `/cmd_vel` max `linear.x` during Nav2 run measured 0.700. Type mismatch returns 409 and displays the reason in UI.

## P21. Saved Maps Are Written to `install/`, Not the Source Tree (Measured 2026-11-22)

- `umeonigiri_webnav.launch.py` passes `install/.../umeonigiri_autonomy/maps` as `maps_dir`. Even with `--symlink-install`, the directory itself is not a symlink — only pre-existing `nav_world.*` files are symlinked to source. Newly saved maps via `/api/map/save` become real files in `install/` (verified: `launch_test_tmp.png/yaml` was created in `ros/install/umeonigiri_autonomy/share/umeonigiri_autonomy/maps/`, not `ros/src/.../maps/`).
- Impact: **`[NEEDS VERIFICATION]`** `rm -rf install` or a clean build deletes saved maps. If maps must persist in source, `maps_dir` design needs revisiting. Currently save → list → delete all operate within `install/` so it functions end-to-end.
- **Fix (2026-12-21)**: `maps_dir` now defaults to `$MEISTER_MAPS_DIR` (`~/.local/share/meister/maps`). The package share directory is passed separately as read-only `builtin_maps_dir`; list merges both and built-in maps cannot be deleted (see Track 4 T4.1).

## P22. Pitfalls for Achieving 30 fps in Simulation (Measured 2026-11-25)

- Gazebo camera rendering is very heavy under `llvmpipe`: 320×240 at 40 Hz gave RTF 0.52, while 80×60 at 45 Hz + 10 ms physics step recovered to RTF 0.90. Tune resolution and `max_step_size` first ([docs/perf/arm-cam-30fps-slam.md](perf/arm-cam-30fps-slam.md)).
- Throttling physics with `gz sim -z 250` **dropped sensor update rate to 9.6 Hz**. To coarsen physics, edit `max_step_size` in the SDF copy instead of using `-z`.
- Combining a 30 Hz publish gate with ~25 ms inference dropped every other frame, falling to 18.6 Hz. Disable the publish gate on paths where inference itself is the rate limiter.
- `/detections` must set `id` to the class name and `results[0].hypothesis.class_id` to the numeric ID; omitting either causes the Web UI vision monitor to show `unknown`.
- Exiting immediately after publishing 1 static image can miss subscribers before DDS discovery completes. Keep `image` test mode alive for 2 seconds before exiting.

## P23. Work in a Worktree, Merge, Then Push (R13)

- Never edit, commit, or push directly on the `main` checkout. A dirty `main` breaks R6's review precondition by obscuring which diff is under review.
- Workflow: From main, `git worktree add -b <type>/<topic> .worktrees/<topic> origin/main` → edit, build, test, and commit inside the worktree → from main, `git merge --no-ff <branch>` → `git push origin main` → `git worktree remove` + `git branch -d`.
- Never run `git push` from inside a worktree. Do not push feature branches unless explicitly requested.
- `.worktrees/` is `.gitignore`d. Because worktree build artifacts (`build/`, `install/`, `log/`) are separate from main, run `colcon` inside the worktree with `ros/` as cwd.
- Reason: Working concurrently on multiple tasks in the main tree mixes uncommitted changes and makes it impossible to trace which changes correspond to which review result at merge time.
