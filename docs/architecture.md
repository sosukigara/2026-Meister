# Architecture — Meister

> Target repository: `sosukigara/2026-Meister`
> For the file-level map, see [docs/code-map.md](code-map.md). For pitfalls, see [docs/pitfalls.md](pitfalls.md). For commands, see [docs/commands.md](commands.md).

## 1. Overview (Semi-Distributed)

Real-time control runs on the ESP32; perception and decision-making run on the PC (ROS 2).

```mermaid
flowchart TB
  subgraph PC["PC / Orange Pi 5 Max (Ubuntu / ROS 2 Jazzy)"]
    WEB["umeonigiri_webnav<br/>Web UI (:8088)"]
    NAV["umeonigiri_autonomy<br/>Nav2 / SLAM"]
    MOVE["umeonigiri_moveit_config<br/>MoveIt 2 / Gazebo arm bridge"]
    VIS["umeonigiri_vision<br/>RKNN YOLO11s (default) / ONNX yolov8n (sim)"]
    SB["umeonigiri_serial_bridge<br/>6W 4WS Kinematics / Odom"]
    FB["umeonigiri_serial_bridge: umeonigiri_foc_bridge<br/>/cmd_vel -> 6W rps (<=14 rps)<br/>/foc/arm, /foc/stop, /foc/wheel_states"]
    IB["umeonigiri_serial_bridge: umeonigiri_imu_bridge<br/>0xA5 0x84 -> /imu/data"]
    NAV -->|"/cmd_vel"| SB
    NAV -->|"/cmd_vel"| FB
    MOVE -->|"/cmd_arm_joint, /cmd_gripper"| SB
    IB -->|"/imu/data"| NAV
    IB -->|"/imu/data"| SB
  end

  subgraph HW["Real Hardware (All USB Links)"]
    MAIN["firmware/main_board/ (ESP32)<br/>0xA5 Binary @ 115200<br/>STS3235 Bus (IDs 1-8) + Rocker/J2 PWM<br/>(MSTE_ENABLE_IMU=1: GY-BNO055 I2C SDA25/SCL26, MSTE_ENABLE_BUS_SERVO=1: Waveshare 25514)"]
    FOC["firmware/foc_sensorless/ x3 (MKS ESP32 FOC V2.0)<br/>FRONT / MID / REAR (M0/M1)<br/>LA8308 90KV @ 12V, AS5600, sl_proto CRC-8 @ 460800"]
    BNO["GY-BNO055 IMU (I2C)<br/>SDA25 / SCL26 @ 0x28 (20Hz -> 0xA5 0x83)"]
  end

  SB <-->|"USB-UART 115200 bps (via USB Hub)"| MAIN
  FB <-->|"USB x3 (/dev/serial/by-path/*) 460800 bps (sl_proto)"| FOC
  BNO -->|"I2C (400 kHz)"| MAIN
```

- Simulation (Gazebo) and the physical robot are **different stages of the same robot**, with simulation serving as the pre-stage for hardware development.
- The `robot:` section of `ros/config/meister_robot.yaml` is the single source of truth for the physical hardware configuration (6 wheels, 4-wheel front/rear steering = STS3235 12V bus servos, LA8308 1:20 drive motors, 180 mm tire diameter, 3S LiPo direct power). See [docs/hardware-configuration.md](hardware-configuration.md) for the consolidated hardware/actuator overview and `docs/datasheets/` for primary specs.
- `firmware/foc_rover/` is the unified PlatformIO project for **MKS ESP32 FOC V2.0** boards driving **LA8308 90KV** motors on the **12 V** rail (3 axle roles × M0/M1 simultaneous dual-channel, independent of `firmware/main_board/`). `foc_winch/` was removed on 2026-11-09 and `foc_test/` was merged into `foc_rover/` on 2026-12-02 (the `firmware/foc_test/` directory was removed; no source remains).
- `firmware/foc_sensorless/` is a separate PlatformIO project for sensorless FOC operation (open-loop I/f startup + `MXLEMMINGObserverSensor` + 1:20 wheel-side AS5600 outer-loop monitoring).
- Recent runtime architecture optimizations: Nav2 servers run composed in `component_container_mt`, `umeonigiri_webnav` shares a single ROS node / `MultiThreadedExecutor` across lightweight workers, and `umeonigiri_lidar` (`d500_node`) supports full 3D azimuth + range tilt compensation from IMU.

## 2. Layers and Dependency Direction (Unidirectional Only)

```
main.cpp → command_dispatch → base_chassis / arm → hal/* → Arduino
                              feedback
hal/bus_protocol ← Arduino-independent (testable with pio test -e native)
```

- `hal/` has no knowledge of upper layers (`arm/`, `base_chassis/`, `main.cpp`) (R8).
- Only `hal/bus_protocol` avoids including Arduino, allowing host-side unit testing.
- `meister_protocol.*` is Arduino-independent. The PC-side CMake build compiles the exact same source files directly, guaranteeing byte-level parity at build time.

## 3. Module Responsibilities

| Module | Responsibility | Notes |
|---|---|---|
| `main.cpp` | `setup`/`loop` and wiring only | ~50 lines; no business logic |
| `command_dispatch` | RX FSM (header → type → payload → checksum) and dispatch to mechanisms | Holds chassis and arm as member instances |
| `base_chassis` | Drive base (6 motors + steering) | No static instances |
| `arm` | 4-DOF arm (yaw, shoulder, elbow, wrist) + gripper | Same as above |
| `feedback` | Periodic `FB_STATE` transmission | Interval defined by `config::kFeedbackIntervalMsActive` (`meister_config.h`) |
| `hal/ledc_pwm` | LEDC wrapper (supports both arduino-esp32 2.x and 3.x) | Isolates API differences here |
| `hal/pwm_servo` | PWM servo (50 Hz LEDC) | DS 150kg, etc. |
| `hal/motor` | DC motor (velocity → duty cycle + direction) | |
| `hal/bus_protocol` | STS/SCS packet codec | Arduino-independent, host-testable |
| `hal/bus_servo` | Bus servo (FEETECH STS3235, etc.) | |
| `meister_protocol` | `TypeId`, axis counts, value ranges, sizes, `Frame` layout | Byte-identical with PC side |
| `meister_config` | Single source of truth for configuration | Includes generated `generated_config.h` |
| `umeonigiri_serial_bridge/include/.../serial_io.hpp` | UART I/O abstraction and `libserial` implementation | Allows injecting fakes from gtest |
| `umeonigiri_serial_bridge/include/.../bridge_core.hpp` | ROS-independent core (watchdog, reopen, RX) | `Clock` is injected |
| `umeonigiri_serial_bridge/src/frames.cpp` / `kinematics.cpp` | Frame assembly and `Twist` → (steering angle, velocity) | Uses firmware's generated config for value ranges in one place |
| `umeonigiri_serial_bridge/src/odometry_publisher.cpp` | `/odom` and `odom -> base_footprint` TF | Depends on `rclcpp`; core remains ROS-independent |
| `umeonigiri_serial_bridge/src/feedback_publisher.cpp` | `/esp32/state` and `/imu/data` | Depends on `rclcpp`; core remains ROS-independent |

## 4. Data Flow

### PC → ESP32 (Commands)
1. Nav2 publishes `/cmd_vel` (`Twist`).
2. `serial_bridge_node` subscribes → `kinematics.cpp` converts to (steering angle, velocity).
3. `frames.cpp` (directly linked against `firmware`'s `meister_protocol.cpp`) encodes the frame → transmits over UART (on arrival, 10–20 Hz).
4. ESP32 `command_dispatch` decodes via RX FSM → dispatches to `base_chassis` / `arm`.
5. ESP32 reapplies the latest command at `MSTE_CONTROL_HZ` (100 Hz).

### ESP32 → PC (Feedback)
1. ESP32 sends `FB_STATE` at `MSTE_FEEDBACK_HZ` (100 Hz).
2. `serial_bridge_node` receives it → publishes `/esp32/state`.

### STS Bus (Half-Duplex)
- `SYNC_WRITE` reaches multiple servos in a single packet (≈0.33 ms for 9 servos).
- Because status readbacks accumulate half-duplex turnaround delays serially, they are polled round-robin in chunks of 2–3 servos per cycle (`MSTE_BUS_READ_CHUNK`).

## 5. Communication Rates (Agreed 2026-09-27)

| Target | Rate | Implementation | Rationale |
|---|---|---|---|
| PC → ESP32 commands | On arrival (10–20 Hz) | Send immediately in `_on_cmd_vel` | Resending identical values adds no information |
| ESP32 command application | 100 Hz (10 ms) | `MSTE_CONTROL_HZ` | Control loop rate; line utilization reduced 41% → 15% |
| ESP32 → PC `FB_STATE` | 100 Hz | `MSTE_FEEDBACK_HZ` (determined by measurement) | `firmware/main_board/README.md` "Measuring Communication Rates" |
| STS commands (`SYNC_WRITE`) | 100 Hz capable | 9 servos in 1 packet | Ample bandwidth headroom |
| STS status readback | Full refresh 30–40 ms | `MSTE_BUS_READ_CHUNK` round-robin | Turnaround delays accumulate serially |

## 6. Design Patterns / Conventions

- **HAL separation**: Hardware dependencies are isolated in `hal/`; upper layers use abstractions (`IServoChannel`).
- **Single source of truth for config**: `meister_config.h` (single path: compile-time `-D` → fallback).
- **Generated artifacts**: `ros/config/meister_robot.yaml` → `tools/gen_config.py` → `hal/generated_config.h`. Mechanisms read the generated constant tables.
- **Bidirectional protocol parity**: Both PC and firmware compile the same `meister_protocol.*`. When changing axis counts, update the firmware config and both test suites.
- **No static globals**: Construct an aggregate in a single location inside `setup()` (R11). Static initialization order across translation units is unspecified.
- **Gating unverified values**: `MSTE_ENABLE_BUS_SERVO=1` and `kRegisterMapVerified=true` are enabled for the confirmed FEETECH STS3235 12V bus; use unreachable sentinel values (`0xFF`) for any future unverified items (R4).
- **Fail-closed on unverified geometry**: As with `kGeometryNotFilled` in `kinematics.cpp`, `Solve()` must fail and emit no commands until geometry is populated (extension of R4).

## 7. Actuator Configuration (Summary — see [docs/hardware-configuration.md](hardware-configuration.md))

| Section | Type | Count | Control Method |
|---|---|---|---|
| Wheel drive | Eaglepower LA8308 90KV (1:20) + AS5600 | 6 | 3x MKS ESP32 FOC V2.0 (USB) |
| Rocker / bogie axes | DS servo 150kg | 4 | PWM (`GPIO 4, 21, 18, 19`) |
| Steering | FEETECH STS3235 12V | 4 | Bus IDs 1–4 (Waveshare 25514 / Akizuki 131227) |
| Arm J1 / J2 | FEETECH STS3235 12V (J1, ID 5) / RDS51150 or RDS5160 (J2, `GPIO 23`) | 2 | Bus (J1) + PWM (J2) |
| Arm J3 / J4 / Gripper | FEETECH STS3235 12V | 1 + 1 + 1 | Bus IDs 6, 7, 8 (Waveshare 25514 / Akizuki 131227) |

> Protocol axis counts (`steering 4ch` in Protocol v2 matching 4 physical STS3235 steering servos / `arm 4ch` / `gripper 1ch` / `rocker 4ch`) are derived from `ros/config/meister_robot.yaml` → `hal/generated_config.h` (R7).

## 8. Unverified Values (Not Filled In by Guesswork)

| Item | Current Value | Status |
|---|---|---|
| `MSTE_BUS_RESP_TIMEOUT_US` | 3000 µs | Timing margin to verify on physical bus |
| `MSTE_BUS_INTER_FRAME_GAP_US` | 200 µs | Timing margin to verify on physical bus |
| `reg::eprom::*` / `reg::sram::*` addresses | Values in respective tables | Verified for STS3235 (`kRegisterMapVerified=true`) |
| `reg::kStepsPerRev` | 4096 | Confirmed from STS3235 datasheet (0.088°/step, 360°/4096); see `docs/datasheets/README.md` |

Primary sources (Feetech official Python SDK 1.0.0 and STS3235 datasheet) confirm instruction codes, frame structure, checksum `~(sum(tx[2..L-2])) & 0xFF`, error bits, ID range, and 4096-step resolution. Verify bus timing margins on hardware.

## 9. Checklist for Configuration Changes

- Changing `MSTE_*` in `platformio.ini` → also update the fallback in `meister_config.h` (`ros/src/` must not reference macros directly).
- Changing protocol axis counts → update `generated_config.h` in firmware and expected values in both firmware and PC tests.
- Changing pin numbers → build `pio run -e esp32dev -e esp32dev_usbuart` (both envs) and run hardware `comm_check`.
- Changing PC C++ code → `colcon test --packages-select umeonigiri_serial_bridge`. Changing firmware → `pio test -e native`.
- Changing physical robot behavior → run all 3 `comm_check` steps (`uplink` / `downlink` / `err_flag`).

For detailed commands, see [docs/commands.md](commands.md). For pitfalls, see [docs/pitfalls.md](pitfalls.md).
