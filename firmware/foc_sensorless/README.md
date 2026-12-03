# FOC Sensorless Drive — Hybrid I/f + Observer & 1/20 Wheel-Side AS5600 (MKS ESP32 FOC V2.0 + LA8308 90KV)

Separated experimental firmware for driving an **LA8308 90KV** wheel motor on **MKS ESP32 FOC V2.0 (12 V / 6 A supply limit)** when the **AS5600** encoder is mounted **only on the 1/20 reduced wheel shaft** (never linked to `motor.linkSensor()`).

## Why Separated From `firmware/foc_rover/`

- `firmware/foc_rover/` pins `espressif32@6.9.0` (ESP-IDF 4.x / Arduino-ESP32 2.0.17) + `askuric/Simple FOC@2.2.1`.
- `MXLEMMINGObserverSensor` + `BLDCMotor::characteriseMotor()` + `tuneCurrentController()` require **SimpleFOC 2.4.0** + **SimpleFOCDrivers 1.0.9**, which require **ESP-IDF 5.x / Arduino-ESP32 3.x** (`pioarduino/platform-espressif32` 55.03.39).
- Keeping this project in `firmware/foc_sensorless/` avoids disturbing the working `firmware/foc_rover/` baseline.

## Architecture

- **Hybrid Observer Mode (`-DUSE_SENSORLESS_OBSERVER=1`, default)**:
  - **Low-speed I/f (`OPENLOOP_RAMP`)**: Drives `velocity_openloop` + `foc_current` with dynamic current scaling (**0.9 A idle -> up to 2.2 A** on AS5600 lag beyond a `0.08 rad/s` 1-LSB quantization deadband). Outer PI speed-up trim is intentionally disabled during low-speed I/f so load lag boosts current rather than pushing synchronous frequency into pull-out.
  - **Phase-synchronized handoff (`OPENLOOP_RAMP -> CLOSEDLOOP_OBS`)**: Waits **200 ms** once observer speed (`>= 18 rad/s`), AS5600 wheel speed (`>= 0.95 rad/s`), and observer-to-open-loop phase angle converge within **±15° jitter** inside the valid +q-axis synchronous load-angle band. Preloads q-axis torque current feedforward (`I_ol * cos(phase_err)`, linearly decayed over 300 ms) and BEMF voltage feedforward for a bumpless transition without torque drop or chatter. Emits a one-shot `#WARN` if climbing I/f exceeds 15 s without observer lock.
  - **Hysteresis soft fallback (`CLOSEDLOOP_OBS -> OPENLOOP_RAMP`)**: When obstacle load drags AS5600 wheel speed below **7.5 wheel RPM** (`0.78 rad/s`) for 100 ms, transitions smoothly back to I/f aligned to `observer_.electrical_angle - pi/2 + dir * 35°` (preserving climbing torque instead of dropping to 0° torque angle) without dead-stopping in `ALIGN_LOCK`.
- **Plan B (`-DUSE_SENSORLESS_OBSERVER=0`)**: `velocity_openloop` + asymmetric accel/decel slew limiter + 50 Hz AS5600 outer velocity PI + dynamic I/f current + stall resync (with a 300 ms direction-reversal grace window for 1/20 gearbox backlash).
- **AS5600 isolation**: `SlBoard` reads raw 12-bit I2C registers (`0x0C/0x0D`) independently at 50 Hz (5 ms timeout) for continuous wheel odometry, outer PI, and stall detection.
- **12 V 6 A (72 W) supply & ±3.3 A INA240A2 safety envelope**:
  - Phase shunt cap: default `L = 2.0 A` (max `2.5 A`), OC trip `2.95 A / 50 ms`, hard trip `3.15 A / 5 ms`, plus 500 ms hardware-timer watchdog on shared `GPIO12` ENABLE.
  - Constant-power DC bus cap (`B <A>`): `2.5 A/motor` for 1-wheel bench; set `B 0.85` for 6-wheel shared **12 V 6 A** operation (`6 × 0.85 A = 5.1 A + logic < 6 A`). Low-speed keeps full climbing phase torque while high-speed automatically throttles torque current.
  - VIN sag foldback: linearly derates current below `10.8 V` (down to 30% at `9.5 V`) before `9.0 V` UVLO, with gentler deceleration slew (`35 rad/s²`) to avoid regenerative OVP spikes on bench supplies.
  - Current loop auto-tuning (`A [Hz]`): uses SimpleFOC 2.4.0's measured `loopfoc_time_us` to set `tuneCurrentController()` at **6%** of `loopFOC()` frequency (120–400 Hz).

## Build & Test

```bash
cd firmware/foc_sensorless
pio run -e sensorless_m0 -e sensorless_m1 -e openloop_m0 -e openloop_m1
pio test -e native
```

## 4-Step Bench Verification Procedure

Wheels off the ground, 12 V 6 A current-limited bench supply, serial monitor at `115200` baud:

1. **Step 1 — Current-sense check (`1`)**: Verifies zero offset (~0.00 A) and 3-phase split probe at 0.22 V (~2.0 A expected, peak < 3.3 A).
2. **Step 2 — R/Lq measurement & auto-tune (`2` or `2 0.22`)**: Runs `motor.characteriseMotor(0.22f)` (clamped 0.10–0.30 V), converts `R_ll -> R_ph = R_ll / 2`, copies `axis_inductance.q -> phase_inductance`, and calls `tuneCurrentController()`.
3. **Step 3 — No-load hybrid startup (`3 5.0`)**: Spins at 5.0 motor rps with outer AS5600 loop OFF. Watch `#STATE ALIGN_LOCK -> OPENLOOP_RAMP -> CLOSEDLOOP_OBS`, `phase_deg`, and run `A` once spinning to re-tune from measured `loopFOC()` Hz. Stop with `S`.
4. **Step 4 — AS5600 outer loop, 12 V 6 A guard & soft fallback (`4 0.30`)**: Commands 0.30 wheel rps (18 wheel RPM). Verify `wheel_rad`/`wheel_rps`, `ibus_a`/`ilim_a`, light hand load triggering `#SOFT_FALLBACK -> I/f` below ~7.5 wheel RPM without stopping, and `B 0.85` for 6-wheel power budget verification.

> **Hardware caution (shared `GPIO12` ENABLE)**: The inactive channel's PWM pins are parked `LOW`, which turns all three low-side MOSFETs ON (3-phase short brake) whenever `GPIO12` ENABLE is HIGH. Disconnect the inactive channel's motor phase leads during 1-channel bench tests so the unpowered wheel does not drag.

## Hardware Measurements Required (`★要確認★`)

Record these values on the real **MKS ESP32 FOC V2.0 + LA8308 90KV + 1/20 wheel-side AS5600** bench before integrating into the 6-wheel ROS 2 pipeline:

| Item | Command / How to Measure | Target / Decision Criteria | Measured Value |
|---|---|---|---|
| **1ch `loopFOC()` frequency** | Step 3 (`3 5.0`), then `?` → `loopFOC=...Hz` | **≥ 3,000 Hz** for 20 PP @ 12 motor rps (240 Hz electrical). SimpleFOC 2.4.0 performs 4× `analogRead()` per `loopFOC()` tick (`MXLEMMINGObserverSensor` + `getFOCCurrents`). If 1ch is < 3 kHz, dual-channel (8× ADC/tick) observer mode on one ESP32 is infeasible → use Plan B or split boards. | **6,536 Hz** (spinning) / **10,870 Hz**; `★要確認★` at the 12 rps ceiling |
| **INA240A2 zero-offset & 3-phase split** | Step 1 (`1`) | Zero offset `≈ 0.00 A`; driven phase `≈ 2×` each return phase at `0.22 V` (`~2.0 A`), peak strictly `< 3.3 A`. | Zero `ia=-0.001 / ib=-0.000 A`; `DRIVE_A` 1.568 A vs return 0.708 A (**ratio 2.21**); peak 1.57 A — **PASS** |
| **Motor `R_ph`, `Ld`, `Lq` & pole pairs** | Step 2 (`2 0.22`) + manual 1-rev detent/electrical-cycle count | Expected `R_ph` `0.06–0.18 Ω`, `Lq` `0.040–0.100 mH`, pole pairs `20` (36N40P) vs `21` (36N42P). Update `sl_config.h` defaults once confirmed. | `R_ll` 0.1519 → **`R_ph` 0.0760 Ω**, then 0.1467 → **0.0734 Ω** (repeatable); `Ld` 0.0450, `Lq` **0.0722 mH** — R below the datasheet 0.093 Ω, defaults updated. Pole pairs `20` still `★要確認★` (no manual detent count yet) |
| **Auto-tuned current PI (`Pq`, `Iq`, `Tf`)** | Step 3 spinning → `A` | Confirm `bw` = 6% of measured `loopFOC()` Hz (120–400 Hz) with no audible oscillation or `iq`/`id` ringing. | `bw=250 Hz` tripped `OC_HARD` before the `kMotionDownsample` fix; `bw=120 Hz` ran stable. Re-measure after the fix: `★要確認★` |
| **Handoff `phase_deg` & torque continuity** | Step 3 (`3 5.0`) & Step 4 (`4 0.30`) CSV log | Smooth `OPENLOOP_RAMP -> CLOSEDLOOP_OBS` without speed dip or immediate `SOFT_FALLBACK` chatter; tune `kHandoffCurrentFfDecayMs` if needed. | **Not reached** before the `kMotionDownsample` fix: a 21° sawtooth in `motor_.electrical_angle` always exceeded `kPhaseJitterMaxRad` (15°). Re-measure: `★要確認★` |
| **AS5600 magnet status & sign** | `E` + forward spin (`3 3.0`) | `i2c=1 MD=1 ML=0 MH=0`; confirm `wheel_rps` sign matches `cmd_m_rps` (toggle `F` and set `kInvertWheelEncoderDefault` if reversed by 1/20 gear stage). | `i2c=1` but **`MD=0 ML=1`** — magnet flux below the AS5600 detect threshold while the angle still tracks correctly, so it does not block acquisition (`as5600Ok()` only tracks raw-angle reads). **Sign was reversed** (cmd +3.00 vs wheel −3.70); `kInvertWheelEncoderDefault` set to `true`. Magnet gap: `★要確認★` |
| **1/20 gearbox backlash reversal time** | Step 4 (`4 0.25` → `4 -0.25`) CSV log | Measure delay from `cmd_m_rps` sign flip to `wheel_rps` sign flip; verify it fits inside `kReversalGraceMs` (`300 ms`) without triggering `#RESYNC`. | `★要確認★` (requires the 1/20 stage fitted; bench run used a direct-drive AS5600) |
| **Soft fallback under load & 6WD power cap** | Step 4 (`4 0.30`, `B 0.85`) + hand load + bench supply ammeter | `#SOFT_FALLBACK -> I/f` holds climbing torque without backward slip; actual DC supply current stays `< 0.85 A` per motor (`< 5.1 A` for 6WD) and VIN stays `> 10.0 V`. | `★要確認★` |

### Known behaviour that looks like a fault but is not

- **`3 <rps>` below 3.82 rps still spins at 3.82 rps.** `sl_state_machine.cpp` raises the ramp goal to
  `kHandoffMotorRadS` (24 rad/s) whenever the command is below it, so `3 3.0` measures 3.8 rps at the shaft.
- **`OPENLOOP_RAMP` can restart twice before `OC_HARD`.** The 4 s `kStartupTimeoutMs` retry climbs back
  through `ALIGN_LOCK`, which briefly re-enters the I/f ramp; that is the resync path, not a crash.
