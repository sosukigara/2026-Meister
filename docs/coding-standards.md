# Coding Standards and Constraints — Meister

> Leave general syntax and formatting to linters and formatters; this document covers only **repository-specific conventions**. For design and layers, see [docs/architecture.md](architecture.md). For pitfalls, see [docs/pitfalls.md](pitfalls.md).

## 1. Tech Stack (Do Not Mix Versions)

- OS: Ubuntu (PC) / ESP32-WROOM-32
- ROS: ROS 2 Jazzy
- Simulator: Gazebo (`ros_gz`)
- Build: `colcon` (ROS packages), PlatformIO (firmware)
- Languages: Python 3 (ROS nodes), C++17 (firmware), YAML (config)
- Detection: ONNX Runtime + YOLOv8n
- Firmware: Arduino framework (`arduino-esp32` 2.x/3.x compatible)

## 2. Approved / Prohibited Libraries

| Purpose | Approved | Prohibited / Notes |
|---|---|---|
| Serial communication (PC) | `libserial` (`pkg_check_modules`) | Do not use `pyserial` |
| Object detection | `onnxruntime` | — |
| HTTP/WebSocket (UI) | Existing `umeonigiri_webnav` (`cpp-httplib`) | Discuss before adding a new framework |
| Firmware PWM | LEDC (`hal/ledc_pwm`) | Never call `ledcXxx` directly |
| Tests (C++) | Unity (`pio test`) | Arduino-dependent code cannot run in `native` tests |
| Tests (ROS/C++) | gtest (`colcon test`) | Keep `rclpy` dependencies isolated on the node side |

- Before adding a new dependency, verify whether the standard library or existing code can cover it.

## 3. Files, Responsibilities, and Size (R1)

- **One responsibility per file**. Consider splitting if a file exceeds 300 lines.
- `main.cpp` contains only `setup`/`loop` and wiring; no business logic.
- Isolate hardware dependencies inside `hal/`.
- Directory layout:
  ```
  firmware/main_board/include/hal/   Hardware abstractions (Arduino deps OK)
  firmware/main_board/src/hal/       Implementations for the above
  firmware/main_board/include/*.h    Mechanisms (base_chassis / arm) and config
  firmware/main_board/src/*.cpp      Implementations for the above
  firmware/main_board/src/main.cpp   setup / loop and wiring only
  ```

## 4. Define Configuration Values in One Place Only (R2)

- Centralize `MSTE_*` defaults in `firmware/main_board/include/meister_config.h`.
- Resolution order uses **one path only**: compile-time `-D` → fallback in `meister_config.h`.
- When both `platformio.ini` `build_flags` and `#ifndef` fallbacks in `meister_config.h` exist, editing only one causes mismatches. Keep both synchronized.
- `ros/src/` must not reference `MSTE_*` macros directly.

## 5. Physical Constants (Pins / IDs / Registers), Units, and Ranges (R3)

- Read a datasheet once and encode the specification in code.
- Example: `firmware/main_board/include/hal/feetech_sts_registers.h` stores frame layout, instruction codes, checksum calculation, and max sizes **with source citations (SDK filename and line number)**.
- Record only values backed by an identifiable source as confirmed; isolate unsourced values in a "Needs Verification" section (R4).
- Annotate units and valid ranges alongside pin assignments and value bounds in `meister_config.h` tables.

## 6. Naming Conventions

- Filenames: `snake_case` (across ROS packages, Python, and C++). ROS package names use `meister_*` / `umeonigiri_*`.
- C++ classes: `PascalCase`. Functions/variables: `camelCase`. Constants: `kPascalCase` (`config::k...`) or `MSTE_*` macros.
- Python: PEP 8 (`snake_case`). ROS nodes use `*_node.py`.
- Test files: `test_*.py` / `test_*/` (Unity).
- Mark unverified values in comments with `[NEEDS VERIFICATION]`.

## 7. Comments Explain WHY Only (R9)

- Do not add decorative separator bars like `// =====` in source files.
- Do not repeat parameter or return types in `///` doc comments (they are already in the signature).
- Keep comments explaining: "what unit is this", "why is this fixed-length", or "what failure does returning 0 indicate".
- Delete "what it does" comments and fix the code instead.
- Automated check (`.omo/session-work/check_header.sh`): The mojibake scan checks only 3 patterns: (1) non-ASCII text immediately followed by 3+ ASCII letters, (2) Hangul, and (3) `U+FFFD`. Do not scan the full CJK range `[\x{4E00}-\x{9FFF}]`, as it triggers false positives on valid CJK characters.

## 8. Unidirectional Layer Dependencies (R8)

- `main.cpp → command_dispatch → base_chassis / arm → hal/*`. `hal/` has no knowledge of upper layers.
- `hal/bus_protocol` does not include Arduino (host-testable).
- `meister_protocol` is Arduino-independent.

## 9. Error Handling Policy

- ESP32: Discard frames with checksum mismatches or invalid lengths (RX FSM). Include `err_flag` in `FB_STATE`.
- PC: Verify via the 3 `comm_check` steps (`uplink` / `downlink` / `err_flag`). Measure rates and drops with `feedback_hz_measure`.
- Mark unverified items as `✗ Unverified` — never write "no issues" (R10).
- Distinguish 4 states: **Confirmed from primary source** (with source filename and line) / **Measured** (with conditions and numbers) / **Needs verification** (not yet obtained, `[NEEDS VERIFICATION]`) / **✗ Unverified** (not yet inspected).

## 10. Test Placement and Execution

- C++: `firmware/main_board/test/test_protocol/`, `test/test_bus_protocol/`, `test/test_kinematics/` (Unity, `pio test -e native`).
- ROS/C++: `ros/src/umeonigiri_serial_bridge/test/` (gtest, `colcon test --packages-select umeonigiri_serial_bridge`).
- Whenever the protocol changes, update expectations in both firmware tests and PC-side tests.

## 11. Commit Granularity (R12)

Do not bundle >1,000-line refactors + new HAL + protocol changes + documentation into a single commit. Recommended split:
1. **Pure refactor** (changes zero bytes of behavior; regression-proven)
2. **Feature addition** (disabled behind a flag that does not affect existing behavior)
3. **Docs and rules**

For pure refactor commits, pass the hardware gate before committing.
