# FOC Sensorless Drive — Hybrid I/f + Observer & 1/20 Wheel-Side AS5600 (MKS ESP32 FOC V2.0 + LA8308 90KV)

Separated experimental firmware for driving an **LA8308 90KV** wheel motor on **MKS ESP32 FOC V2.0 (12 V / 6 A supply limit)** when the **AS5600** encoder is mounted **only on the 1/20 reduced wheel shaft** (never linked to `motor.linkSensor()`).

## Why Separated From `firmware/foc_rover/`

- `firmware/foc_rover/` pins `espressif32@6.9.0` (ESP-IDF 4.x / Arduino-ESP32 2.0.17) + `askuric/Simple FOC@2.2.1`.
- `MXLEMMINGObserverSensor` + `BLDCMotor::characteriseMotor()` + `tuneCurrentController()` require **SimpleFOC 2.4.0** + **SimpleFOCDrivers 1.0.9**, which require **ESP-IDF 5.x / Arduino-ESP32 3.x** (`pioarduino/platform-espressif32` 55.03.39).
- Keeping this project in `firmware/foc_sensorless/` avoids disturbing the working `firmware/foc_rover/` baseline.

## Architecture

- **Hybrid Observer Mode (`-DUSE_SENSORLESS_OBSERVER=1`, default)**:
  - **Low-speed I/f (`OPENLOOP_RAMP`)**: Drives `velocity_openloop` + `foc_current` with dynamic current scaling (**0.9 A idle -> up to 2.2 A** on AS5600 lag) and outer AS5600 PI trim.
  - **Phase-synchronized handoff (`OPENLOOP_RAMP -> CLOSEDLOOP_OBS`)**: Waits **200 ms** once observer speed (`>= 18 rad/s`), AS5600 wheel speed (`>= 0.95 rad/s`), and observer-to-open-loop phase angle converge within **±15° jitter** inside the valid +q-axis synchronous load-angle band. Resets rotated open-loop current integrators and preloads BEMF feedforward for a bumpless transition.
  - **Hysteresis soft fallback (`CLOSEDLOOP_OBS -> OPENLOOP_RAMP`)**: When obstacle load drags AS5600 wheel speed below **7.5 wheel RPM** (`0.78 rad/s`) for 100 ms, transitions smoothly back to I/f aligned to `observer_.electrical_angle - pi/2` instead of dead-stopping in `ALIGN_LOCK`.
- **Plan B (`-DUSE_SENSORLESS_OBSERVER=0`)**: `velocity_openloop` + asymmetric accel/decel slew limiter + 50 Hz AS5600 outer velocity PI + dynamic I/f current + stall resync.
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
