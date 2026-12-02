# FOC Sensorless Drive — 1/20 Wheel-Side AS5600 Architecture (MKS ESP32 FOC V2.0 + LA8308 90KV)

Separated experimental firmware for driving an **LA8308 90KV** wheel motor on **MKS ESP32 FOC V2.0 (12 V)** when the **AS5600** encoder is mounted **only on the 1/20 reduced wheel shaft** (never linked to `motor.linkSensor()`).

## Why Separated From `firmware/foc_rover/`

- `firmware/foc_rover/` pins `espressif32@6.9.0` (ESP-IDF 4.x / Arduino-ESP32 2.0.17) + `askuric/Simple FOC@2.2.1`.
- `MXLEMMINGObserverSensor` + `BLDCMotor::characteriseMotor()` require **SimpleFOC 2.4.0** + **SimpleFOCDrivers 1.0.9**, which require **ESP-IDF 5.x / Arduino-ESP32 3.x** (`pioarduino/platform-espressif32` 55.03.39).
- Keeping this project in `firmware/foc_sensorless/` avoids disturbing the working `firmware/foc_rover/` baseline.

## Architecture

- **Plan A (`-DUSE_SENSORLESS_OBSERVER=1`, default)**: `MXLEMMINGObserverSensor` + `foc_current` velocity control with a startup state machine (`ALIGN_LOCK` -> `OPENLOOP_RAMP` -> `CLOSEDLOOP_OBSERVER`).
- **Plan B (`-DUSE_SENSORLESS_OBSERVER=0`)**: `velocity_openloop` + acceleration slew-rate limiter + independent 50 Hz AS5600 outer velocity PI + stall detection & auto-resync.
- **AS5600 isolation**: `SlBoard` reads raw 12-bit I2C registers (`0x0C/0x0D`) independently at 50 Hz for wheel odometry, outer velocity PI trim, and stall/desync detection. It does **not** inherit from `Sensor` and can never be passed to `motor.linkSensor()`.
- **Sub-3.3 A INA240A2 safety envelope**: INA240A2 (`R010` = 10 mΩ confirmed on hardware 2026-12-02, × 50 gain) clips at **±3.3 A**. Defaults: `L = 2.0 A` (max `2.5 A`), `V = 2.5 V` (max `8.0 V` via `V`), OC trip `2.95 A / 50 ms`, hard trip `3.15 A / 5 ms`, plus a 500 ms hardware-timer watchdog dropping shared `GPIO12` ENABLE.

## Build & Test

```bash
cd firmware/foc_sensorless
pio run -e sensorless_m0 -e sensorless_m1 -e openloop_m0 -e openloop_m1
pio test -e native
```

## 4-Step Bench Verification Procedure

Wheels off the ground, 12 V current-limited bench supply, serial monitor at `115200` baud:

1. **Step 1 — Current-sense check (`1`)**: Verifies zero offset (~0.00 A) and 3-phase individual excitation at 0.25 V (~1.8 A expected, driven phase ~2× each return phase, peak < 3.3 A).
2. **Step 2 — R/L measurement (`2` or `2 0.22`)**: Runs `motor.characteriseMotor(0.22f)` (clamped 0.10–0.30 V so LA8308 stays below ±3.3 A), converts SimpleFOC's line-to-line `R_ll` to phase-to-neutral `R_ph = R_ll / 2` for `MXLEMMINGObserverSensor`, and checks against LA8308 KV90 defaults (`R_ph = 0.110 Ω`, `L_ph = 0.0631 mH`).
3. **Step 3 — No-load sensorless startup (`3 4.0`)**: Spins the motor at 4.0 motor rps with outer AS5600 loop OFF. Watch `#STATE ALIGN_LOCK -> OPENLOOP_RAMP -> CLOSEDLOOP_OBS` and CSV `obs_m_rps`, `iq`, `id`. Stop with `S`.
4. **Step 4 — AS5600 outer loop & odometry (`4 0.25`)**: Commands 0.25 wheel rps (5.0 motor rps through 1/20 gear). Verifies `wheel_rad` / `wheel_rps` telemetry, outer PI `trim`, and stall `#RESYNC`.

## Pass / Fail Evaluation Criteria (Wheels Off Ground, 1 Wheel)

1. **Pre-spin baseline**: Zero-offset within `0 ± 0.05 A` (Step 1); Step 2 `R_ph` in `0.08–0.18 Ω` (`R_ll 0.16–0.36 Ω`) and `L_ph` in `40–100 µH`.
2. **Startup handoff**: Smooth spin-up within **0.3–0.5 s** (`ALIGN_LOCK -> OPENLOOP_RAMP -> CLOSEDLOOP_OBS`) with no kickback, cogging, or sustained current saturation.
3. **Steady no-load FOC check (key criterion)**: At 30–60 wheel RPM (0.5–1.0 wheel rps / 10–20 motor rps), no-load current stays **0.3–0.8 A** (< 1 A, low `|id|`) and `obs_m_rps / 20.0` matches AS5600 `wheel_rps` within a few percent (if sign is inverted by gear stage, press `F`).
4. **Load, reversal & min-speed**: Light hand load increases `iq` smoothly without stalling; forward <-> reverse crosses gear backlash cleanly; record lowest stable wheel RPM for upper-layer velocity clamping.
