# Concurrent 30fps Arm-Camera Object Detection + Classification and SLAM - Benchmark Log

## Purpose and Verdict

This configuration runs "arm-camera ROS image topic -> NPU (RKNN) detection/classification -> `/detections`" near 30fps in a headless simulation without GViz GUI or RViz, while running `slam_toolbox` at a real-time factor (RTF) of >= 0.8 in the same session. **All conditions were verified by measurement**.

Single-command launch (with `ros/` in the worktree as cwd, and ROS + install sourced):

```bash
export ROS_DOMAIN_ID=5 ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe   # P13: llvmpipe is required
source /opt/ros/jazzy/setup.bash && source ros/install/setup.bash
ros2 launch umeonigiri_autonomy arm_vision_slam.launch.py world:=maze sensor_profile:=lite
```

The `gui` argument is always `false` in this launch file. Neither RViz, Nav2, nor the Web UI is started.
The default behavior of existing `mapping_nav.launch.py` / `pc_vision.launch.py` is unchanged.

## Environment

| Item | Value |
|---|---|
| Hardware | Orange Pi 5 Max / RK3588 / Ubuntu + ROS 2 Jazzy / Gazebo 8.15 |
| Rendering | llvmpipe (Mali/Panfrost GL 3.3 breaks lidar, P13) |
| Model | `yolov8n-zoo.rknn` (Rockchip-optimized yolov8n converted to INT8, fixed 640x640 input) |
| Inference | `yolo_grasp_node` (C++ / librknnrt, decoded directly in int8) |
| Arm camera | 80x60 / gz `update_rate=45` sim Hz / rgb8 / `/arm_camera_image` -> `/arm_camera/image_raw` |
| Physics | `/tmp/meister_maze_step_0.01.sdf` (only `max_step_size` in maze.sdf changed from 0.001 -> 0.01) |
| Base camera | 1 sim Hz (pipeline kept; concentrates rendering CPU on the arm camera) |
| Lidar | lite: 360 points / 5 sim Hz |
| CPU | 8 cores. gz 3.60, NPU node 0.61, bridge 0.17, SLAM 0.07 cores (20s integral, [final_cpu.txt](logs/final_cpu.txt)) |

## Arm Camera Mounting (URDF)

Included [sensor definition](../../ros/src/umeonigiri_description/urdf/arm_camera.xacro) from [robot.urdf.xacro](../../ros/src/umeonigiri_description/urdf/robot.urdf.xacro).

| Item | Value |
|---|---|
| Parent -> Child | `base_link` -> `arm_base_link` -> `arm_upper_link` -> `arm_forearm_link` -> `arm_end_effector_link` -> `arm_camera_link` |
| All joints | `fixed` (ROS-side arm control unimplemented; fixed pose mimicking the physical 4-axis arm) |
| Camera parent | `arm_end_effector_link` (end effector) |
| Position | `xyz="0.03 0 -0.01"` m from end effector |
| Orientation | `rpy="0 -0.349 0"` (+X forward, pitch -20 deg looking down at tabletop/floor) |
| Resolution / Rate | 80x60 / 45 sim Hz (Xacro default is 320x240 / 40 Hz; overridden via launch args) |
| gz / ROS topic | `/arm_camera_image` -> `/arm_camera/image_raw` |
| Base camera | `/camera/image_raw` kept as before |

On the physical robot, **Needs Verification**: the exact device/mount correspondence (camera model, USB bus, end-effector mounting bracket, focal length) is unconfirmed. `/dev/video0` is expected to be used as the arm camera, but persistent device naming (`by-id`) will be required if connected alongside the physical base camera.
All values in the table above are for simulation and must not be reused directly for the physical hardware.

## Measured Values (2026-11-25 / 20s Continuous Run)

| Condition | Measured | Verdict | Evidence |
|---|---|---|---|
| `/arm_camera/image_raw` | **41.830 Hz** (20s / window 848, trailing average) | Measured (>= 28 satisfied) | [final_camera_hz.txt](logs/final_camera_hz.txt) |
| `/detections` | **39.099 Hz** (20s / window 873, trailing average) | Measured (>= 28 satisfied) | [final_detections_hz.txt](logs/final_detections_hz.txt) |
| `/clock` RTF | **0.905 / 0.925** (2 x 20s in same session) | Measured (>= 0.8) | [final_measure_45.txt](logs/final_measure_45.txt) |
| `slam_toolbox` | `active [3]` | Measured | [final_slam_tf.txt](logs/final_slam_tf.txt) |
| `/scan` | 4.706 Hz (lite=5 sim Hz x RTF) | Measured | [final_scan_hz.txt](logs/final_scan_hz.txt) |
| `/map` | 1.000 Hz (`map_update_interval: 1.0`) | Measured | [final_map_hz.txt](logs/final_map_hz.txt) |
| TF | `map -> odom` readable via `tf2_echo`; arm links present in `/tf_static` | Measured | [final_slam_tf.txt](logs/final_slam_tf.txt), [tf_static excerpt](logs/map_tf_r8.txt) |
| Headless | No `rviz2`; only `gz sim -s -r ...` (no GUI process) | Measured | [final_headless.txt](logs/final_headless.txt) |
| Duplicate publishing | `Publisher count: 1` (remains 1 after kill.sh -> restart) | Measured | `topic info` right before [final_slam_tf.txt](logs/final_slam_tf.txt) |
| Classification | Static images: `id='person' class_id='0'`, `id='bus' class_id='5'` | Measured | [static_detection_detail.txt](logs/static_detection_detail.txt) |
| Build / gtest | `./build.sh` succeeded, `umeonigiri_vision` 82 tests 0 failures | Measured | Re-run verification steps in this doc |
| Existing launch regression | `mapping_nav.launch.py` (`gui:=false/lite`): 1 publisher each for `/camera/image_raw` and `/arm_camera/image_raw`, `slam_toolbox` active, Web UI `/api/map` HTTP 200 | Measured | [regression_check.txt](logs/regression_check.txt) |

The absence of `/detections` in this regression launch is simply the existing `vision_launch()` behavior of not starting the detection node when no ONNX model is present in the worktree (P19), not a regression.
The V4L2 input path of the NPU node on physical hardware is **Unverified** due to lack of a physical camera (static image path and topic path are measured).

`/detections` puts the class name in `id` and the numeric ID in `results[0].hypothesis.class_id`.
Because the Web UI uses `id` as the display label, omitting either causes the recognition monitor to show `unknown` ([detection_msg.hpp](../../ros/src/umeonigiri_vision/include/umeonigiri_vision/detection_msg.hpp)).

## Image Input and Overhead Removal

- gz bridge outputs `rgb8`. `BgrFromImageMsg` in [image_util.cpp](../../ros/src/umeonigiri_vision/src/image_util.cpp) converts it to BGR (supports rgb8/rgba8/mono8, etc., and handles step padding).
- Subscriptions are retained as class members (do not discard the return value of `create_subscription`, P12).
- With topic input, the inference thread publishes `/detections` on every frame, while `/detection_image` and `/grasp_image` are rendered **only when subscribers are present**.
- Direct V4L2 input (`/dev/video0`) remains the default. In simulation, explicitly select `use_topic_input:=true` and `image_topic:=/arm_camera/image_raw`.
- The `detection_fps` gate is kept as a general feature with tests, but is set to 0 (disabled) in this configuration, because with ~25 ms inference time a 30 Hz gate dropped every other frame and reduced rate to 18.6 Hz.

## Alternatives Tried and Failed

| Attempt | Result | Verdict |
|---|---|---|
| 320x240 / 40 sim Hz / 1ms step | camera 24.5 Hz, detections 19.1 Hz, RTF 0.521 | Rejected (both RTF and rate insufficient) |
| 160x120 / 40 sim Hz / 1ms step | camera 29.6 Hz, RTF 0.631, detections 18.6 Hz (gate bottleneck) | Rejected |
| Decimate physics with `gz sim -z 250` | camera dropped to 9.6 Hz (sensor updates also slowed down) | Rejected |
| Enable 30 Hz publish gate | Dropped every other frame against ~25 ms inference -> detections 18.6 Hz | Rejected |
| 80x60 / 50 sim Hz / 4ms step | camera 41.9, detections 38.4 Hz, RTF 0.789 | RTF below 0.8 |
| 80x60 / 50 sim Hz / 8ms step | RTF 0.800 borderline, unstable reproducibility | Rejected |
| **80x60 / 45 sim Hz / 10ms step** | **camera 41.8, detections 39.1 Hz, RTF 0.905 / 0.925** | **Confirmed (Selected)** |

## Unverified / Caveats

- The arm camera feed in the maze world was dark, so `/detections` during runtime returned empty arrays.
  Classification itself is verified on static images (`bus.jpg`). Whether objects in the simulation appear properly in the arm camera **Needs Verification** (lighting / object placement issue).
- The known issue where INT8 quantization pins class confidence at 0.5 remains (`tools/grasp/README.md`).
  Recalibration with brighter images **Needs Verification**.
- Physical arm camera performance, mounting, and device name **Need Verification** (see table above).
- Simulation CPU values scale with `/clock` publish rate and must not be reused for physical hardware estimates (P13).

## Verification Steps (Reproduction)

```bash
# Build & test (inside worktree)
PATH=/usr/bin:/bin:/usr/local/bin ./build.sh
cd ros && PATH=/usr/bin:/bin:/usr/local/bin bash -c \
  'source /opt/ros/jazzy/setup.bash && source install/setup.bash && \
   colcon test --packages-select umeonigiri_vision && colcon test-result --verbose'

# Measurement (separate shell; launch running in background)
cd /home/so/Meistar/.worktrees/arm-cam-30fps-slam
export ROS_DOMAIN_ID=5 ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
source /opt/ros/jazzy/setup.bash && source ros/install/setup.bash
ros2 topic hz /arm_camera/image_raw     # 20 s
ros2 topic hz /detections               # 20 s
python3 docs/perf/measure_rtf.py --seconds 20
ros2 lifecycle get /slam_toolbox
ros2 topic hz /scan && ros2 topic hz /map
ros2 run tf2_ros tf2_echo map odom
pgrep -a rviz2; pgrep -af 'gz sim'      # no rviz2 / -s only
./kill.sh                               # cleanup
```
