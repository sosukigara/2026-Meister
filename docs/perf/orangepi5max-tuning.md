# Autonomous Navigation & Arm-Vision Tuning Guide for Orange Pi 5 Max (RK3588)

## 1. Launch Modes

```bash
# Mapping (10Hz LiDAR + differential IMU/encoder + Smac Hybrid-A* + lightweight Ackermann MPPI)
ros2 launch umeonigiri_autonomy real_robot.launch.py \
  nav_mode:=mapping controller_profile:=mppi

# Autonomous navigation on a pre-built map (AMCL non-holonomic config)
ros2 launch umeonigiri_autonomy real_robot.launch.py \
  nav_mode:=localization localization_backend:=amcl \
  map:=/path/to/map.yaml

# Autonomous navigation on a pre-built map (SLAM Toolbox localization mode)
ros2 launch umeonigiri_autonomy real_robot.launch.py \
  nav_mode:=localization localization_backend:=slam_toolbox \
  map:=/path/to/map_posegraph

# Ultra-low-CPU fallback (RPP with reversing support)
ros2 launch umeonigiri_autonomy real_robot.launch.py \
  nav_mode:=localization controller_profile:=rpp map:=/path/to/map.yaml
```

To enable actual encoder feedback via `FB_STATE`, append `use_encoder_feedback:=true`.

## 2. RK3588 big.LITTLE Core Affinity (Default `rk3588_affinity:=true`)

- **Cortex-A76 (CPU 4-7)**: `controller_server` (MPPI), `planner_server` (Smac Hybrid-A*), `slam_toolbox` / `amcl`, `yolo_grasp_node`
- **Cortex-A55 (CPU 0-3)**: `d500_node`, `umeonigiri_serial_bridge`, `robot_state_publisher`, `velocity_smoother`, `behavior_server`, `bt_navigator`
- `OMP_NUM_THREADS=2` / `OPENBLAS_NUM_THREADS=2` / `opencv_threads:=2` prevent thread contention across OpenCV, Eigen, and Ceres.

## 3. 25FPS Arm Object Detection Model Conversion (RK3588 3-NPU-Core Parallel)

```bash
# INT8 (e.g., yolov8m / yolo11m)
python3 tools/rknn/convert_yolov8.py \
  --onnx /tmp/yolov8m.onnx --dataset /tmp/coco_eval/calib.txt \
  --quant i8 --out ros/src/umeonigiri_vision/models/yolov8m-zoo.rknn

# FP16 (prioritizes small-object recall; maintains 25FPS across 3 parallel NPU cores)
python3 tools/rknn/convert_yolov8.py \
  --onnx /tmp/yolo11s.onnx --quant fp16 \
  --out ros/src/umeonigiri_vision/models/yolo11s-zoo.rknn
```

In environments with `librga` installed, CMake automatically detects it and enables `HAVE_LIBRGA`. When absent, it automatically falls back to the OpenCV path.
