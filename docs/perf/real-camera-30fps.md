# Achieving 30Hz Detection with Physical Camera Input (2026-11-26 / RK3588)

## Conclusion

The USB camera on this machine had a physical ceiling of **25 real frames/s**. Because inference takes 18.7-28.5 ms (~35-53 fps) and has headroom, we added a **fixed 30Hz publish scheduler** to the C++ node that reuses the latest frame to publish `/detections` near 30Hz.

**"30fps" is the publish rate of detection results, not 31 new frames per second from the camera.**
Against 25 real input frames/s, roughly 5 times/s it re-runs inference on the previous frame. This is explicitly documented as a constraint.

## Evidence That the Camera Is 25fps

USB device: `1b71:0057 Fushicai USB2.0 Camera` (`/dev/video0`, UVC / USB2 480M). Only **YUYV** format is supported (no MJPEG).

| Method | Requested | Measured |
|---|---|---|
| `v4l2-ctl --set-parm=30 --stream-mmap --stream-count=750` | 30 fps | Stream reports **25.01 fps**; 750 frames took 30.71 s (~24.4 fps) |
| `ffmpeg -f v4l2 -framerate 30 -video_size 640x480 -t 20` | 30 fps | `frame= 500`, `time=19.96`, **fps=25** |
| ROS `yolo_grasp_node` (`output_fps:=0`) | Camera-synced | `/detections` **25.004 Hz** |
| Direct V4L2 measurement at 320x240 / 640x360 | 30 fps | Both **24.99 fps** |
| `--set-parm=60` | Clamped to 30 | 300 frames in 12.76 s (~23.5 fps), no improvement |

The driver reports the requested `Frames per second: 30.000 (30/1)`, but the actual stream is 25 frames/s. Why it runs at 25 instead of 30 **Needs Verification** (camera-side clock or UVC bandwidth configuration). Because measurements confirmed that changing software buffer count (1/2/3) or resolution made no difference, those experimental parameters were not left in the code.

## Implementation (C++)

`ros/src/umeonigiri_vision/src/yolo_grasp_node.cpp`:

- New parameter `output_fps` (double, default `0.0`). `0` preserves the existing camera-synced publishing. Setting `30.0` causes a dedicated thread to publish on the latest frame at a fixed interval.
- The capture thread now only swaps in the latest frame, decoupled from publishing.
- `detection_image` / `grasp_image` are rendered only when subscribers are present (same as the existing topic input path; avoids rendering 640x480 every frame).
- The existing `detection_fps` gate is for simulation and remains `0` here.

Launch arguments:

```bash
# Direct launch (model and labels use existing install paths)
ros2 run umeonigiri_vision yolo_grasp_node --ros-args \
  -p device:=/dev/video0 -p output_fps:=30.0 -p conf:=0.35

# Physical robot launch (via pc_vision; default 30Hz, set 0 to revert to camera-synced)
ros2 launch umeonigiri_autonomy real_robot.launch.py vision_backend:=npu
```

## Measurements (`output_fps=30.0`)

| Item | Value |
|---|---|
| `/detections` 20-30s | **29.50 Hz** (30s continuous, window 841) |
| Max publish interval | **0.035 s** (final measurement; 0.090-0.125 s before render gating) |
| Inference time | 18.7-28.5 ms / frame |
| Real input frames | 25 frames/s (above) |
| Build / test | `./build.sh` succeeded, 118 tests 0 failures |

Before / after (same `ros2 topic hz /detections`):
`output_fps:=0` gave **25.004 Hz** -> `output_fps:=30.0` gives **29.50 Hz**.
The average is slightly below 30 because the scheduler checks at 1ms granularity, while the period itself stays within 33ms (max interval 35ms).

## Attempts and Failures

| Attempt | Result |
|---|---|
| Buffer count 1 -> 2 -> 3 | Stayed at 25Hz. Reason: camera-side bottleneck (isolated by measurement) |
| 640x480 -> 320x240 | Stayed at 25Hz (inference improved to 22-27ms, but input was the bottleneck) |
| Initial 30Hz thread implementation | Inference thread consumed `has_frame_`, dropping publish rate to 0.41 Hz. Fixed to wait only for the first frame and check `latest_` presence thereafter |
| Render 640x480 every frame | Max interval 0.125 s. Gating rendering on subscriber presence improved it to 0.090 s |

## Unverified

- Physical arm camera (model, mount, `/dev/video0` assignment) **Needs Verification**.
  A generic PC camera was used here.
- Whether 30Hz publishing causes any issues on the arm control side (handling duplicate frames) is **Unverified**.
- Score pinning at 0.5 under INT8 quantization remains as before.

## Fixed 25Hz and Web UI Rate Stabilization (2026-11-26 Night)

Because the requirement changed from "emulate 30Hz" to "lock to the physical camera's 25Hz," the default was reverted to 25Hz. At the same time, we fixed a C++-side issue where the Web UI display rate fluctuated between 5 and 20Hz.

| Change | Basis |
|---|---|
| Set `output_fps` default to 25.0 (`pc_vision.launch.py` / `real_robot.launch.py`) | Real input is 25 frames/s; stop pseudo-30Hz via frame reuse |
| Downscale display image to `annotated_width=320` (default 320; 0 for original resolution) | Sending 921KB at 640x480 over `best_effort` caused DDS fragment loss, stalling Web UI subscription for 200-1500ms. Measurements showed encoding itself took only 2-6ms; transport was the bottleneck |
| Change `VisionCache` fps window from "last 20 frames" to "last 2 seconds" | With a frame-count window, stale samples remained when arrivals paused, causing the display to jitter |
| Keep Web UI Subscriber QoS as `best_effort` | Switching to `reliable` stalled the publisher waiting for ACKs on 921KB images, degrading to 9Hz / 24s stale (measured); reverted |

Final measurement (20s, with browser recognition monitor open):

| Item | Value |
|---|---|
| `/detections` | **24.731 Hz** (max interval 42ms) |
| `/detection_image` | **24.730 Hz** (max interval 44ms) |
| Web UI `/api/vision` fps | **24.6-24.8** (20 consecutive checks, `frame_age` <= 43ms) |
| Display resolution | 320x240 |
| Build / test | Succeeded, 233 tests 0 failures |

Temporary encoding-time logging was removed from the final code.
Setting `annotated_width=0` restores the original 640x480 resolution, but reintroduces the DDS fragment loss noted above (trade-off explicitly documented).
