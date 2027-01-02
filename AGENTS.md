# AGENTS.md — Meister Development Rules (Index)

> Target repository: `sosukigara/2026-Meister`
> Every rule below is grounded in a real mistake made during development on 2026-09-27.
> **This file is the primary index (keep within 200–300 lines). Details live in `docs/`.**
> Code map: [docs/code-map.md](docs/code-map.md).

---

## 1. Project Purpose and Roles

Robot control software for an autonomous mobile robot based on ROS 2 (Jazzy) + Gazebo.
Simulation (dev) and the real machine (planned) are different stages of the same robot;
simulation serves as the preliminary stage for real-machine development.

- Simulation stage (implemented): mapping with SLAM, autonomous navigation with Nav2,
  4-DOF virtual arm with MoveIt 2 / Gazebo auto-grasp (`umeonigiri_moveit_config`), and
  teleoperation via Web UI (`umeonigiri_webnav`).
- Real machine (in progress): 6-wheel rocker-bogie + 4WS + ESP32 + 4-DOF arm + LD-D500 LiDAR + GY-BNO055 IMU.
  Physical arm hardware integration and real-world grasping remain **unverified**; treat any
  untested physical-arm claim as ✗ unverified. Where each behaviour lives: [docs/code-map.md](docs/code-map.md).

MCU / firmware projects (PlatformIO):
- `firmware/main_board/`: main ESP32 (steering, 4-DOF arm, gripper, `0xA5` binary protocol).
- `firmware/foc_rover/`: unified FOC drive project (MKS ESP32 FOC V2.0, LA8308 90KV @ 12 V, 3 axle roles × M0/M1 dual-channel; `foc_test/` merged on 2026-12-02).
- `firmware/foc_sensorless/`: sensorless FOC drive (hybrid I/f + MXLEMMING observer + 1:20 wheel-side AS5600).
- `firmware/m5stack_imu/`: M5Stack Tab5 BMI270 IMU (`0xA5 0x84` 22-byte frame @ 50 Hz).
- `firmware/imu_preview/`: bench preview firmware for the GY-BNO055 IMU (live serial + web view).
- `firmware/pwm_servo_adjust/`: standalone PWM servo bench (drive/adjust a single PWM channel).
- `firmware/foc_test/`: removed (merged into `foc_rover/` on 2026-12-02; no source remains).

Goals: **G1** auto-drive / **G2** retrieve objects with the arm / **G3** manual operation.
G1 is served by the nav, LiDAR, serial bridge and FOC layers. G2 is implemented in Gazebo
simulation (`umeonigiri_moveit_config`) and pending physical-hardware verification. G3 is the
Web UI command path (`umeonigiri_webnav`).

## 2. Tech Stack

| Layer | Technology |
|---|---|
| OS (PC) | Ubuntu |
| Middleware | ROS 2 Jazzy |
| Simulator | Gazebo (ros_gz) |
| Build (ROS) | colcon (workspace root: `ros/`) |
| Build (FW) | PlatformIO |
| Languages | Python 3 / C++17 / YAML |
| Detection | RKNN NPU (YOLO11s default model, 20Hz-rated on NPU) + ONNX Runtime (yolov8n, simulation/CPU fallback) |
| FW framework | Arduino (both arduino-esp32 2.x/3.x supported) |
| Tests (C++) | Unity (`pio test -e native`) |
| Tests (ROS/C++) | gtest (`colcon test`) |

Details: [docs/coding-standards.md](docs/coding-standards.md) §1-2.

## 3. Verification and Command Summary

Use `firmware/main_board/` as cwd for pio commands, `ros/` as cwd for ros2 commands (R6).

```bash
# Build (from repo root)
./build
(cd firmware/main_board && pio run -e esp32dev -e esp32dev_usbuart -e esp32s3dev_usbuart)
# Tests (./build defaults to BUILD_TESTING=OFF, so build tests first)
(cd firmware/main_board && pio test -e native)
BUILD_TESTING=ON ./build && (cd ros && colcon test --packages-select umeonigiri_serial_bridge && colcon test-result --verbose)
# Real-machine verification
ros2 run umeonigiri_serial_bridge umeonigiri_comm_check --port /dev/ttyUSB0
ros2 run umeonigiri_serial_bridge umeonigiri_hz_measure --port /dev/ttyUSB0 --expect-hz 100
```

Do not commit until the real-machine `comm_check` passes all 3 steps. Run all 5 firmware builds/variants.
Full version: [docs/commands.md](docs/commands.md).

## 4. Absolute Rules (NG List)

1. **One file, one responsibility; consider splitting beyond 300 lines** (R1) → [coding-standards §3](docs/coding-standards.md)
2. **Define each setting in exactly one place** (R2) → [coding-standards §4](docs/coding-standards.md)
3. **Physical constants live in code, in tables with sources** (R3) → [coding-standards §5](docs/coding-standards.md)
4. **Never fill in unmeasured values from memory; isolate and gate them** (R4) → [pitfalls P1](docs/pitfalls.md)
5. **After an edit rejection, verify what was applied via file:line** (R5) → [pitfalls P2](docs/pitfalls.md)
6. **One review pass before every push** (R6) → [pitfalls P3](docs/pitfalls.md)
7. **Consolidate breaking changes into one config location before landing** (R7) → [pitfalls P4](docs/pitfalls.md)
8. **Layer dependencies are one-directional** (R8) → [architecture §2](docs/architecture.md) / [coding-standards §8](docs/coding-standards.md)
9. **Comments explain WHY only** (R9) → [coding-standards §7](docs/coding-standards.md)
10. **Never close unverified work as "no problem"** (R10) → [pitfalls P6](docs/pitfalls.md)
11. **Never rely on static initialization order** (R11) → [pitfalls P5](docs/pitfalls.md)
12. **Split commits into reviewable units** (R12) → [pitfalls P7](docs/pitfalls.md)
13. **All work happens in a worktree and lands by merge; never work on `main` directly** (R13) → §4.1 / [pitfalls P23](docs/pitfalls.md)

Additional NGs:
- Avoid abusing `Any` (add type hints)
- `hal/` must not know its upper layers. Never call into `hal/*` internals from above
- `ros/src/` must not reference `MSTE_*` macros directly
- When changing the protocol axis count, update the firmware config and the firmware/PC tests together
- Never break what already works in order to move forward
- Never edit files, build, or commit in the main checkout (`/home/so/Meister`) as part of a task
- Never `git push` from inside a feature worktree; only the main checkout pushes after merging

## 4.1 Worktree Workflow (R13 — mandatory)

```
/home/so/Meister  (main checkout, branch main)   ← fetch / merge / review / push ONLY
  └─ .worktrees/<topic>  (branch <type>/<topic>)  ← all edits, builds, tests, commits
```

1. **Start** (from the main checkout):
   `git fetch origin && git worktree add -b <type>/<topic> .worktrees/<topic> origin/main`
   Types: `feat/` `fix/` `docs/` `chore/`. `.worktrees/` is already gitignored.
2. **Work**: every file edit, build, test and commit happens inside that worktree.
   The main checkout stays on `main` with a clean working tree.
3. **Review** before landing (R6): read the diff in the worktree (`git diff main...HEAD`).
4. **Land**: commit in the worktree → in the main checkout
   `git merge --no-ff <type>/<topic>` → `git push origin main`.
   Push only after the merge. Do not push the feature branch unless asked.
5. **Cleanup** after the push is confirmed:
   `git worktree remove .worktrees/<topic> && git branch -d <type>/<topic>`.
6. If a worktree is genuinely impossible (e.g. the task is about the checkout itself),
   say so explicitly in the report *before* touching `main`.

## 5. Pointers to Docs

| File | Contents |
|---|---|
| [docs/architecture.md](docs/architecture.md) | Overall design, module responsibilities, data flow, design patterns |
| [docs/coding-standards.md](docs/coding-standards.md) | Naming, prohibitions, libraries, comments, test placement |
| [docs/commands.md](docs/commands.md) | Run / test / verification commands |
| [docs/pitfalls.md](docs/pitfalls.md) | Traps AI has fallen into before, project-specific constraints |
| [docs/code-map.md](docs/code-map.md) | File-level code map — where each behaviour lives |
| [docs/README.md](docs/README.md) | ドキュメントハブ（全体索引・目的別の読み順・保守ルール） |
| [docs/appendix/README.md](docs/appendix/README.md) | 付録インデックス（参照資料・過去の検証記録・移行メモ） |
| [docs/datasheets/](docs/datasheets/README.md) | 部品の一次情報（PDF）と、値の出所。物理値はここを見る |
| [docs/appendix/moveit-setup.md](docs/appendix/moveit-setup.md) | MoveIt 2・仮想アーム構成と検証記録 |
| [docs/appendix/cad-urdf-import-guide.md](docs/appendix/cad-urdf-import-guide.md) | STEP CAD → URDF / STL インポート手順 |
| [docs/perf/README.md](docs/perf/README.md) | 性能・精度ベンチマーク記録インデックス |
| [docs/superpowers/README.md](docs/superpowers/README.md) | 個別機能の短期設計書（specs）・実装計画（plans） |
| [tools/servo_bus/README.md](tools/servo_bus/README.md) | STS3235 バスサーボの PC 直接制御（Waveshare 25514）・zero 較正・スイープ |
| [docs/DESIGN.md](docs/DESIGN.md) | Web UI 運行コンソールのビジュアル仕様（Meister Field Instrument Console：工業用無彩色計器コンソール） |
| [docs/PRODUCT.md](docs/PRODUCT.md) | 運行コンソールのプロダクト定義（DESIGN.md と対になる） |

## 6. Tacit Knowledge (Excerpt — Not Obvious from Code Alone)

- Protocol: `firmware/main_board/include/meister_protocol.h` / `src/meister_protocol.cpp` is the single implementation. `ros/src/umeonigiri_serial_bridge/CMakeLists.txt` compiles the same source, so PC and firmware stay byte-identical. Change the axis count in the firmware config and both test suites.
- Timing: PC→ESP32 on arrival, ESP32 applies at 100 Hz, FB_STATE at 100 Hz, STS read-back round-robin at 30–40 ms.
- Part datasheets are in `docs/datasheets/` (LA8308, STS3235, STS3215). All bus servos are unified on **FEETECH STS3235 12V** (`MSTE_ENABLE_BUS_SERVO=1`, `kStepsPerRev=4096`, `kRegisterMapVerified=true`); `MSTE_BUS_RESP_TIMEOUT_US=3000µs` and `MSTE_BUS_INTER_FRAME_GAP_US=200µs` stay ★要確認★.
- Network: HTTPS is reachable (curl / urllib to GitHub, PyPI, feetechrc, S3 all return 200, 2026-11-22).
  Search engines still return empty result pages, so fetch known URLs directly instead of searching.
  pip is available.
- Avoid ESP32 strapping pins (GPIO 5 / GPIO 12): gripper moved to STS3235 ID 8, rocker PWM uses GPIO 4, 21, 18, 19, and arm J2 PWM uses GPIO 23.
- Specify `upload_port` by-id (prevents misflashing the M5Stack).
- `ROS_AUTOMATIC_DISCOVERY_RANGE="${MEISTER_DISCOVERY_RANGE:-SUBNET}"` in `launch`, `scripts/launch_arm_gasp.sh`, and `scripts/launch_vision.sh` (replacing deprecated `ROS_LOCALHOST_ONLY=1`) applies to child processes only; override with `MEISTER_DISCOVERY_RANGE=LOCALHOST` if needed.

## 7. Review Verdict Vocabulary (R10)

- **Confirmed from a primary source** (can name the source file and line)
- **Measured** (measurement conditions and values exist)
- **Needs confirmation** (not yet obtained. Write `★要確認★` plus where it is isolated)
- **✗ Unverified** (not yet looked at. Never write "no problem")
