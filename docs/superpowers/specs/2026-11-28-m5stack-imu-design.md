# M5Stack Tab5 IMU Firmware Design (Short Design)

## Intent / Why

We want to read the M5Stack Tab5's built-in BMI270 6-axis IMU, stream it reliably to a PC, and simultaneously visualize its status on the Tab5's own 5-inch screen. Because the existing `main_board` firmware only sends BNO055 yaw via `FB_IMU`, we are adding a new firmware project under `firmware/` to handle 6-axis data. The GUI is displayed on the **Tab5 device screen** (PC-side GUI is out of scope for this iteration, per user choice).

## Goals / Non-Goals / Anti-Goals

- Goals
  - Periodically read Tab5's 3-axis acceleration and 3-axis angular velocity via M5Unified.
  - Stream 6-axis data to the PC over USB CDC serial at 20 Hz.
  - Display 6-axis numeric values, bar graphs, roll/pitch, transmit rate, and TX status on the Tab5 screen.
  - Prove frame encoding/decoding via native unit tests.
  - Prove that the ESP32-P4 build succeeds.
- Non-Goals
  - Creating a PC-side receiver app, GUI, or ROS node.
  - Modifying `main_board` protocol, configuration, or behavior.
  - Implementing advanced attitude estimation (such as a complementary filter); only simple roll/pitch for display.
- Anti-Goals
  - Claiming physical hardware operation is "verified" while Tab5 is disconnected.
  - Treating guessed physical or register values as measured values (R4).

## Constraints

- Follow AGENTS.md R1-R13, especially R2 (single place for config), R3 (table with sources for physical constants), R8 (unidirectional layer dependencies), and R13 (work in a worktree, do not touch `main`).
- New project name is `firmware/m5stack_imu/` (all existing directories use lowercase snake_case).
- Board is PlatformIO `m5stack-tab5-p4` (verified via `pio boards`), Arduino framework.
- Libraries: M5Unified >= 0.2.23 / M5GFX >= 0.2.30 (required for Tab5 screen reset handling, [M5Stack Official Docs](https://docs.m5stack.com/en/core/Tab5)).
- Data units: accel = G, gyro = deg/s ([M5Unified IMU Docs](https://context7.com/m5stack/m5unified/llms.txt), [M5Unified Source Conversion Parameters](https://github.com/m5stack/M5Unified/blob/master/src/utility/IMU_Class.cpp)).
- Transmission via USB CDC (Arduino `Serial`, 115200 baud). Physical port name depends on the environment and **Needs Verification** (was `/dev/ttyACM0` in past environments, noted in AGENTS.md).
- Tab5 is not currently connected to the development PC (`ls /dev/serial/by-id` shows only `main_board` at `/dev/ttyUSB0`). Hardware verification will happen after connection.
- Display drivers vary across units (ILI9881C+GT911 / ST7123 / ST7121). Rely on recent M5Unified + M5GFX versions rather than selecting drivers in firmware.

## Approaches (2 Options Considered)

1. **Custom binary frame (Selected)** - Follows the existing protocol's `0xA5 + type + XOR` pattern, sending 6-axis data as int16 fixed-point plus timestamp using type `0x84`. Strong error-frame detection and easy to write unit tests for `payload`. Requires a lightweight parser on the PC side, but since the PC side is not being built in this iteration, we will document the frame spec in the README for later implementation.
2. **ASCII line streaming** - Sends `IMU,t,ax,ay,az,gx,gy,gz` newline-delimited. Convenient to read directly in a serial monitor, but larger in size and leaves dropped-line handling and numeric precision rules ambiguous. Rejected.

User selected Option A (2026-11-28).

## Chosen Implementation

- Create a new PlatformIO project in `firmware/m5stack_imu/`. Put protocol and config in `include/`, and 3 small modules in `src/` for IMU acquisition, GUI rendering, and transmission.
- Frame format (20 bytes): `[0xA5][0x84][timestamp_ms u32 LE][ax,ay,az,gx,gy,gz: int16 LE][status u8][xor]`
  - Scales are accel 1 G = 1000, gyro 1 deg/s = 100 (a protocol representation choice, not a measured value). Out-of-range values are clamped, and a clamping flag is set in `status`.
  - XOR uses the existing scheme where all bytes in the frame (including the checksum itself) XOR to 0.
- Rate defaults to 20 Hz. Configuration values live in a single place in `include/imu_config.h` (R2).
- GUI renders directly to M5GFX's `M5.Display`. Instead of clearing the whole screen every time, overwrite only the value areas to suppress flicker.
- Transmission uses `Serial.write()` in binary. Do not mix text into the serial monitor for logging (to avoid frame corruption); emit only 1 startup log line.
- Tests verify encoding, decoding, bad checksums, clamping, and boundary values via `pio test -e native`. Physical ESP32-P4 hardware **Needs Verification**.

## Open Details (Builder Discretion)

- File names, function names, and test names may be chosen during implementation, provided the separation of responsibilities (`protocol` / `imu_sampler` / `display_view`) is preserved.
- Exact screen layout coordinates and colors may be decided during implementation, as long as 6-axis values, roll/pitch, Hz, and TX status are simultaneously visible.
- Because physical hardware is disconnected, flashing the board and verifying the display will be done by the user after connecting Tab5; document the steps in the README.
