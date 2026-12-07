# Non-Empty Arm Camera + NPU Detections Measurement (Concurrent Headless SLAM)

## Purpose and Verdict

In the previous [arm-cam-30fps-slam.md](arm-cam-30fps-slam.md), `/detections` at 39.1 Hz was measured, but the `detections` field in the messages was an empty array. Here, we demonstrate by measurement that **non-empty detections with class names continue at >= 28 Hz without stopping headless SLAM**.

**Verdict: All conditions Measured / Confirmed (below). Image source is (b) a textured test target.**
Physical arm-camera recognition remains **Needs Verification** (see below).

## Image Source (Honest Record)

The choice for Condition 2 is **(b) a textured target added to the world for testing that yields detections**.

- The input is Gazebo's arm camera `/arm_camera/image_raw` itself (80x60 / rgb8), with the NPU node subscribing to the ROS image topic. Image replay (c) is not used.
- However, what the camera views is not a natural worksite, but a **test plane** [vision_target.sdf](../../ros/src/umeonigiri_autonomy/worlds/vision_target.sdf) injected into the `/tmp` SDF copy only when `vision_target:=true`.
  The plane is textured with [detection_target.jpg](../../ros/src/umeonigiri_autonomy/worlds/detection_target.jpg) (a copy of [docs/perf/bus.jpg](bus.jpg)) and illuminated by a point light.
- Therefore, **this does not claim that "a physical camera recognized real-world objects."**
  This target exists to reproducibly measure the NPU topic input -> detection -> classification -> publish pipeline running concurrently with SLAM.
- The physical arm camera (model / mount / `/dev/video0` assignment / focal length) and detection performance on real-world footage **Need Verification** (unchanged from the previous document).
  The NPU's direct V4L2 input path is also **Unverified** due to lack of a physical camera.

## Single-Command Launch

```bash
cd /home/so/Meister/.worktrees/arm-cam-live-detections   # inside worktree
export ROS_DOMAIN_ID=5 ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe   # llvmpipe required (P13)
source /opt/ros/jazzy/setup.bash && source ros/install/setup.bash
ros2 launch umeonigiri_autonomy arm_vision_slam.launch.py \
    world:=maze sensor_profile:=lite vision_target:=true
```

`vision_target` defaults to `false`. Omitting it yields the same maze and behavior as before (`/tmp/meister_maze_step_0.01.sdf`, empty detection arrays).
RTF fluctuates in measurements, so take at least 2 runs.

## Configuration (Previous Setup Preserved)

| Item | Value | Basis |
|---|---|---|
| Arm camera | 80x60 / 45 sim Hz / rgb8 | launch default (same as before; overridable via args) |
| Physics step | 0.01 s | `physics_step` default (same as before) |
| gz | `-s -r` (headless) | `arm_vision_slam.launch.py` always sets `gui:=false` |
| RViz / Nav2 / Web UI | Not launched | Same |
| Lidar / base camera | lite 360 pts / 5 sim Hz / 1 sim Hz | Same |
| NPU input | `use_topic_input:=true`, `image_topic:=/arm_camera/image_raw` | Same |
| `detection_fps` | 0 (gate disabled) | 30 Hz gate collided in phase with ~25 ms inference and dropped to 18.6 Hz |
| New argument | `vision_target:=true` (default false, maze only) | [arm_vision_slam.launch.py](../../ros/src/umeonigiri_autonomy/launch/arm_vision_slam.launch.py) / [simulation.launch.py](../../ros/src/umeonigiri_autonomy/launch/simulation.launch.py) |

Configuration lives in a single place: SDF injection is handled by `inject_vision_target()` in [simulation.launch.py](../../ros/src/umeonigiri_autonomy/launch/simulation.launch.py), and the target geometry and texture name are in the single file [vision_target.sdf](../../ros/src/umeonigiri_autonomy/worlds/vision_target.sdf).
`maze.sdf` itself is unmodified.

## Measured Values (2026-11-25 / 20s Continuous, Multiple Runs)

| Condition | Measured | Verdict | Evidence |
|---|---|---|---|
| `/arm_camera/image_raw` | **38.901 Hz** (20s / window 631, trailing average; another run 39.121) | Measured (>= 28) | [live_camera_hz.txt](logs/live_camera_hz.txt) |
| `/detections` | **36.944 Hz** (20s / window 674, trailing average; another run 37.718) | Measured (>= 28) | [live_detections_hz.txt](logs/live_detections_hz.txt) |
| Non-empty continuity | **667 / 667 messages non-empty (100%)**, 20.014s, 33.327 Hz, 1334 total detections | Measured | [live_detections_20s.txt](logs/live_detections_20s.txt) |
| Class name / numeric ID | `id='person'`, `results[0].hypothesis.class_id='0'` (score 0.500 / 0.473) verified in live messages | Confirmed (includes 3 raw message excerpts) | [live_detections_20s.txt](logs/live_detections_20s.txt) |
| RTF | **0.863 / 0.849 / 0.869** (20s x 3); also 0.853 / 0.835 in a separate session | Measured (all >= 0.8) | [live_rtf_final.txt](logs/live_rtf_final.txt), [live_rtf.txt](logs/live_rtf.txt) |
| `slam_toolbox` | `active [3]` | Measured | [live_slam_tf_headless.txt](logs/live_slam_tf_headless.txt) |
| `/scan` | 4.257 Hz | Measured | Same as above |
| `/map` | 1.000 Hz | Measured | Same as above |
| TF `map -> odom` | Retrieved via `tf2_echo` (translation/rotation output) | Measured | Same as above |
| `/detections` publisher | 1 (remains 1 after kill.sh -> restart) | Measured | Same as above |
| Headless | No `rviz2`, only `gz sim -s -r /tmp/meister_maze_step_0.01_vision.sdf` | Measured | Same as above, [live_final_launch.log](logs/live_final_launch.log) |
| Camera feed | Textured target actually visible (80x60 raw frame) | Measured | [live_attempt4_camera.png](logs/live_attempt4_camera.png) |
| Build / test | `./build.sh` succeeded, `umeonigiri_vision` **82 tests 0 failures**, 103 tests 0 failures overall including 3 new pytests | Measured | See "Build & Test" below |
| Regression | No change in default launch, `mapping_nav.launch.py` behavior, base camera, or Web UI | Measured | [live_regression_default.txt](logs/live_regression_default.txt), [live_regression_mapping_nav.txt](logs/live_regression_mapping_nav.txt) |

The contract putting the class name in `id` and the numeric ID in `results[0].hypothesis.class_id` is defined in [detection_msg.hpp](../../ros/src/umeonigiri_vision/include/umeonigiri_vision/detection_msg.hpp). Because the Web UI uses `id` as the display label, omitting either causes the recognition monitor to show `unknown`.

## Attempts and Failures (Log)

| # | Attempt | Result | Verdict |
|---|---|---|---|
| 1 | Inject fragment containing `<?xml ...?>` | gz failed to launch with `XML_ERROR_PARSING_DECLARATION` | Rejected ([log](logs/live_attempt1_xml_declaration_error.log)) |
| 2 | Place textured plane only (unlit) | Rendered dark in camera, 0 detections | Rejected ([log](logs/live_attempt2_target_unlit.log), [image](logs/live_attempt2_camera.png)) |
| 3 | Brighten with `emissive=0.55` | Washed out white, texture vanished, 0 detections | Rejected ([log](logs/live_attempt3_emissive_washed.log), [image](logs/live_attempt3_camera.png)) |
| 4 | Point light in front of plane + PBR `albedo_map` | Image recognizable, 2 detections/frame, RTF 0.835-0.869 | **Confirmed (Selected)** |
| 5 | Drop point light and self-illuminate with `emissive_map` | Detections appeared, but RTF 0.778 / 0.861 (one run below 0.8) | Rejected ([log](logs/live_attempt5_selflit.log), [image](logs/live_exp5_selflit_camera.png)) |

Detected objects are primarily `person` in `bus.jpg` (2 instances). At low 80x60 resolution, `bus` itself was not detected. This is a property of the measurement target, not an inability of the model to recognize `bus` (at 640x640 static image, `bus` is also detected; [static_detection_detail.txt](logs/static_detection_detail.txt)).

The known issue where INT8 quantization pins score at 0.5 remains (`tools/grasp/README.md`).

## Build & Test (Run Inside Worktree)

```bash
cd /home/so/Meister/.worktrees/arm-cam-live-detections
PATH=/usr/bin:/bin:/usr/local/bin ./build.sh            # 6 packages finished, exit 0
cd ros && PATH=/usr/bin:/bin:/usr/local/bin bash -c \
  'source /opt/ros/jazzy/setup.bash && source install/setup.bash && \
   colcon test --packages-select umeonigiri_vision umeonigiri_autonomy && \
   colcon test-result --verbose'
# => 103 tests, 0 errors, 0 failures, 0 skipped
#    umeonigiri_vision alone => 82 tests, 0 failures
```

Added [test_vision_target.py](../../ros/src/umeonigiri_autonomy/test/test_vision_target.py) (3 tests) for the new code: verifying that the fragment is valid SDF, that injection does not modify the default world, and that unresolved placeholders are rejected.

## Reproduction Steps (Measurement)

```bash
# Launch using "Single-Command Launch" above. In another shell after sourcing:
export ROS_DOMAIN_ID=5 ROS_LOCALHOST_ONLY=1
source /opt/ros/jazzy/setup.bash && source ros/install/setup.bash
cd /home/so/Meister/.worktrees/arm-cam-live-detections
timeout 21 ros2 topic hz /arm_camera/image_raw
timeout 21 ros2 topic hz /detections
python3 docs/perf/capture_detections_live.py --seconds 20 \
    --out docs/perf/logs/live_detections_20s.txt --excerpts 3
python3 docs/perf/capture_arm_image.py --out /tmp/arm.png
for i in 1 2 3; do python3 docs/perf/measure_rtf.py --seconds 20; done
ros2 lifecycle get /slam_toolbox
timeout 11 ros2 topic hz /scan && timeout 11 ros2 topic hz /map
timeout 6 ros2 run tf2_ros tf2_echo map odom
pgrep -a rviz2; pgrep -af 'gz sim'
./kill.sh
```

## Independent Reproduction (2026-11-25, Separate Session from Author)

After merging `fix/arm-cam-live-detections` into `main`, the same steps were re-executed using the worktree build artifacts (logs in `/tmp` are generated by the reproduction script and are not included in the repository).

| Item | Independent Measurement | Verdict |
|---|---|---|
| `./build.sh` / gtest | 6 packages succeeded, `umeonigiri_vision` + `umeonigiri_autonomy` 103 tests 0 failures | Measured |
| `/arm_camera/image_raw` | 39.071 Hz (20s) | Measured |
| `/detections` | 37.662 Hz (20s) | Measured |
| Non-empty detections | 752 / 752 messages (20.007s, 37.586 Hz), `detection_count_total=1504`, `id='person'` / `class_id='0'` | Measured / Confirmed |
| `slam_toolbox` | active, `/scan` 4.318 Hz, gz `-s -r` only, no rviz2 | Measured |
| Cleanup | No gz / launch / yolo nodes after `./kill.sh` | Measured |

RTF is **conditional**: in 20s measurements in the independent session, it was 0.794 (first run) and 0.820 / 0.816 / 0.800 / 0.853 / 0.803 (5 consecutive runs). Lower than the author's 0.849-0.869, **with one run slightly below 0.8**. Changing `physics_step` to 0.02 still yielded variance (0.754 / 0.811 / 0.881), so the default remains 0.01.
Thus, "RTF always >= 0.8" cannot be claimed as Measured and **Needs Verification** (depends on host load).
Concurrent 30fps detection and SLAM operation itself is reproduced as shown above.
