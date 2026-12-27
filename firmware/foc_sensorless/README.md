# FOC Sensorless Drive — Hybrid I/f + Observer & 1/20 Wheel-Side AS5600 (MKS ESP32 FOC V2.0 + LA8308 90KV)

Separated experimental firmware for driving an **LA8308 90KV** wheel motor on **MKS ESP32 FOC V2.0 (12 V / 6 A supply limit)** when the **AS5600** encoder is mounted **only on the 1/20 reduced wheel shaft** (never linked to `motor.linkSensor()`).

## Why Separated From `firmware/foc_rover/`

- `firmware/foc_rover/` pins `espressif32@6.9.0` (ESP-IDF 4.x / Arduino-ESP32 2.0.17) + `askuric/Simple FOC@2.2.1`.
- `MXLEMMINGObserverSensor` + `BLDCMotor::characteriseMotor()` + `tuneCurrentController()` require **SimpleFOC 2.4.0** + **SimpleFOCDrivers 1.0.9**, which require **ESP-IDF 5.x / Arduino-ESP32 3.x** (`pioarduino/platform-espressif32` 55.03.39).
- Keeping this project in `firmware/foc_sensorless/` avoids disturbing the working `firmware/foc_rover/` baseline.

## Architecture

- **Plan B (`-DUSE_SENSORLESS_OBSERVER=0`, adopted default: `openloop_m0` / `openloop_m1`)**: `velocity_openloop` + `foc_current` (`U <= 1.5 A` default) + asymmetric accel/decel slew limiter + 50 Hz AS5600 outer velocity PI + dynamic I/f current + stall resync (with a 300 ms direction-reversal grace window for 1/20 gearbox backlash). Verified stable across **2.0–6.5 motor rps** (0.18–0.97 A DC supply/motor, matching the 6WD 12 V 6 A budget).
- **Plan A — Hybrid Active-Flux Ortega Mode (`-DUSE_SENSORLESS_OBSERVER=1`, v0.4.0, bench verification pending)**:
  - **Low-speed Adaptive I/f (`OPENLOOP_RAMP`)**: Drives `velocity_openloop` + `foc_current` with MathWorks active-power oscillation damping (`ActivePowerDamper`), BEMF + d-q decoupling feedforward (`Ld=45.0 uH`, `Lq=72.2 uH`), and pre-emptive active-power + AS5600 lag current scaling (**0.9 A idle -> up to 2.2 A**).
  - **Active-Flux Ortega + 2nd-order PLL (`CLOSEDLOOP_OBS`)**: Replaces `MXLEMMINGObserverSensor` with `ActiveFluxOrtegaSensor` (observer-side EG2133 dead-time compensation `D <V>`, Boldea Active Flux `x - Lq*i`, normalized Ortega norm correction `G <rad/s>`, bounded d-axis LESO, and low-bandwidth 1/20 AS5600 velocity guidance into the PLL). Handoff starts at 2.5 rps (`15.7 rad/s`) with cosine-scaled bumpless current decay.
  - **Hysteresis soft fallback (`CLOSEDLOOP_OBS -> OPENLOOP_RAMP`)**: Transitions smoothly back to I/f aligned to `observer_.electrical_angle - pi/2 + dir * 35°` without dead-stopping in `ALIGN_LOCK`.
- **AS5600 isolation**: `SlBoard` reads raw 12-bit I2C registers (`0x0C/0x0D`) independently at **100 Hz** (5 ms timeout) through a 2nd-order `AlphaBetaFilter` for low-lag wheel odometry, PLL velocity guidance, low-bandwidth outer PI (`P=1.2, I=3.0`), and stall detection.
- **AS5600 I2C noise hardening (software-only, ~20 cm cable, 2026-12-28)**:
  - I2C clock **100 kHz** (`kI2cClockHz`); up to 3 reads per tick with 2-of-3 consistency (shortest-angle tolerance ±4 counts) and rejection of corrupted raw high nibbles.
  - Plausibility gates before unwrap/odometry: angular delta <= `kAs5600MaxTrackCountsPerSec` (8192 counts/s = 2.0 wheel rps) + 8 counts slack, then `AlphaBetaFilter` prediction residual <= 0.10 rad. One noisy read is dropped without a fake turn or velocity spike.
  - 3 consecutive failed/rejected ticks (~30 ms) sets `as5600Ok=false`, clears filter velocity, and zeroes wheel velocity (200 ms lost-fault unchanged). After 3 consecutive bus-failure ticks (NACK/timeout), bit-bang 9 SCL pulses + STOP, re-init `Wire` at 100 kHz, and defer AS5600 fast-mode restore to the next good read (CONF read twice and written only when both bytes agree); a bus-responsive failure (corrupt/inconsistent) resets the consecutive bus-failure streak; recovery resets velocity 0.
  - `E` appends counters: `nack=` (bus-failure ticks), `corrupt=` (invalid-nibble attempts), `mismatch=` (ticks with no consistent pair), `jump=` (delta rejects), `resid=` (residual rejects), `rec=` (bus recoveries). Thresholds are `★要確認★` pending 20 cm cable bench measurements.
- **AS5600 raw read path**: `sl_encoder_guard` (`as5600BytesValid`, `as5600ShortestDeltaCounts`, `findConsistentAngleSample`, `As5600Tracker`) holds the Arduino-independent validation/tracking logic and is covered by native Unity tests.
- **12 V 6 A (72 W) supply & ±3.3 A INA240A2 safety envelope**:
  - Phase shunt cap: default `L = 2.0 A` (max `2.5 A`), OC trip `2.95 A / 50 ms`, hard trip `3.15 A / 5 ms`, plus 500 ms hardware-timer watchdog on shared `GPIO12` ENABLE.
  - Constant-power DC bus cap (`B <A>`): `2.5 A/motor` for 1-wheel bench; set `B 0.85` for 6-wheel shared **12 V 6 A** operation (`6 × 0.85 A = 5.1 A + logic < 6 A`). Low-speed keeps full climbing phase torque while high-speed automatically throttles torque current.
  - VIN sag foldback: linearly derates current below `10.8 V` (down to 30% at `9.5 V`) before `9.0 V` UVLO, with gentler deceleration slew (`35 rad/s²`) to avoid regenerative OVP spikes on bench supplies.
  - Current loop auto-tuning (`A [Hz]`): uses SimpleFOC 2.4.0's measured `loopfoc_time_us` to set `tuneCurrentController()` at **6%** of `loopFOC()` frequency (120–400 Hz).

## Build & Test

```bash
cd firmware/foc_sensorless
# 1-channel bench targets (single-side experiment, inactive channel safely parked)
pio run -e openloop_m0 -e openloop_m1 -e sensorless_m0 -e sensorless_m1
# 2-channel 6WD axle targets (M0 + M1 simultaneous, umeonigiri_foc_bridge compatible)
pio run -e openloop_front -e openloop_mid -e openloop_rear
pio run -e sensorless_front -e sensorless_mid -e sensorless_rear
pio test -e native
```

### 6-Wheel Synchronized Speed Operation (`openloop_front` / `openloop_mid` / `openloop_rear`)

- **Synchronous frequency lock**: Plan B (`OPENLOOP_PLANB`) holds the exact commanded I/f frequency without outer PI speed-up trim (keeping all 6 wheels locked within ±0.1–0.5%), while AS5600 lag triggers dynamic I/f current boost (`0.9 -> 1.5 A`) and stall resync.
- **2-channel bridge protocol**: Supports `M <0|1>`, `C` (current-sense alignment), `L <amps>`, `W <motor_rps>` (500 ms deadman), and `S` (all-channel stop), streaming `t_s,ch,mech_rad,vel_rps,iq_a,mode` where `vel_rps` is AS5600-measured motor-equivalent rps. Defaults to `B 0.85` (6WD 12 V 6 A budget) and cross-stops both channels on shared-`GPIO12` fault.
- **PC-side cooperative slowdown (`umeonigiri_foc_bridge`)**: Monitors all 6 wheels' AS5600 telemetry; if any wheel lags below 65% of target or enters `RESYNC`, all 6 wheels are scaled down uniformly (down to 40%) so the rover stays straight while the loaded wheel recovers.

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
| **1ch `loopFOC()` frequency** | Step 3 (`3 5.0`), then `?` → `loopFOC=...Hz` | **≥ 3,000 Hz** for 20 PP @ 12 motor rps (240 Hz electrical). SimpleFOC 2.4.0 performs 4× `analogRead()` per `loopFOC()` tick (`MXLEMMINGObserverSensor` + `getFOCCurrents`). If 1ch is < 3 kHz, dual-channel (8× ADC/tick) observer mode on one ESP32 is infeasible → use Plan B or split boards. | **6,536 / 10,870 Hz** (Plan A) / **11,765 Hz** (Plan B) — **PASS** (headroom for 2ch Plan B on one ESP32) |
| **INA240A2 zero-offset & 3-phase split** | Step 1 (`1`) | Zero offset `≈ 0.00 A`; driven phase `≈ 2×` each return phase at `0.22 V` (`~2.0 A`), peak strictly `< 3.3 A`. | Zero `ia=-0.001 / ib=-0.000 A`; `DRIVE_A` 1.568 A vs return 0.708 A (**ratio 2.21**); peak 1.57 A — **PASS** |
| **Motor `R_ph`, `Ld`, `Lq` & pole pairs** | Step 2 (`2 0.22`) + manual 1-rev detent/electrical-cycle count | Expected `R_ph` `0.06–0.18 Ω`, `Lq` `0.040–0.100 mH`, pole pairs `20` (36N40P) vs `21` (36N42P). Update `sl_config.h` defaults once confirmed. | `R_ll` 0.1519 → **`R_ph` 0.0760 Ω**, then 0.1467 → **0.0734 Ω** (repeatable); `Ld` 0.0450, `Lq` **0.0722 mH** — defaults updated (`0.075 Ω`, `0.071 mH`). Pole pairs `20` matches measured speed within 1%; manual detent count still `★要確認★` |
| **Auto-tuned current PI (`Pq`, `Iq`, `Tf`)** | Step 3 spinning → `A` | Confirm `bw` = 6% of measured `loopFOC()` Hz (120–400 Hz) with no audible oscillation or `iq`/`id` ringing. | Works across `bw = 120–400 Hz` after `kMotionDownsample = 0`, but `U >= 1.8 A` trips `OC_HARD (>3.15 A)` on `R_ph = 0.074 Ω`. Default set to **`U = 1.5 A`**, `bw = 150 Hz` |
| **Handoff `phase_deg` & torque continuity** | Step 3 (`3 5.0`) & Step 4 (`4 0.30`) CSV log | Smooth `OPENLOOP_RAMP -> CLOSEDLOOP_OBS` without speed dip or immediate `SOFT_FALLBACK` chatter; tune `kHandoffCurrentFfDecayMs` if needed. | **Plan A**: reaches `CLOSEDLOOP_OBS` after `kMotionDownsample = 0`, but cannot hold (`obs` collapses, `id = 4.65 A` → `OC_HARD` across 2–8 rps / 120–400 Hz) — **NOT VIABLE**. **Plan B** requires no handoff — **ADOPTED** |
| **AS5600 magnet status & sign** | `E` + forward spin (`3 3.0`) | `i2c=1 MD=1 ML=0 MH=0`; confirm `wheel_rps` sign matches `cmd_m_rps` (toggle `F` and set `kInvertWheelEncoderDefault` if reversed by 1/20 gear stage). | `i2c=1` but **`MD=0 ML=1`** (angle tracks cleanly; tighten magnet gap to 1–2 mm on final assembly). **Sign was reversed**; `kInvertWheelEncoderDefault = true` applied. Final 1/20 gear sign & magnet gap: `★要確認★` |
| **1/20 gearbox backlash reversal time** | Step 4 (`4 0.25` → `4 -0.25`) CSV log | Measure delay from `cmd_m_rps` sign flip to `wheel_rps` sign flip; verify it fits inside `kReversalGraceMs` (`300 ms`) without triggering `#RESYNC`. | `★要確認★` (requires the 1/20 stage fitted; 2026-12-03 bench run used a direct-drive AS5600) |
| **Soft fallback under load & 6WD power cap** | Step 4 (`4 0.30`, `B 0.85`) + hand load + bench supply ammeter | Plan B / Hybrid holds climbing torque; actual DC supply current stays `< 0.85 A` per motor (`< 5.1 A` for 6WD) and VIN stays `> 10.0 V`. | `★要確認★` (requires the 1/20 stage fitted; no-load 1-motor DC draw at 6.5 rps measured `0.97 A`) |
| **v0.4.0 Dead-time `D <V>` & Ortega gain `G` (M10–M11)** | `sensorless_m0`: `3 3.0` / `3 2.5` + sweep `D 0.10..0.30`, `G 600..2000` | `CLOSEDLOOP_OBS` holds >= 30 s down to 2.0–2.5 rps with `|id| < 0.25 A` and speed error < 2%. | `★要確認★` (defaults `D=0.20 V`, `R_extra=0.025 Ω`, `G=1200`; see `docs/experiment-plan.md` §9) |
| **v0.4.0 Plan B 7.0+ rps envelope & 100 Hz loopFOC (M12, M15)** | `openloop_m0` (`3 7.0..9.0`) + `sensorless_m0` (`?`) | Active damping + decoupling FF stabilizes 7.0+ rps without `OC_HARD`; 1ch `loopFOC()` stays `>= 3,000 Hz` at 100 Hz I2C. | `★要確認★` (see `docs/experiment-plan.md` §9) |
| **v0.4.0 1/20 AS5600 outer PI & load recovery (M13–M14)** | `sensorless_m0` (`4 0.15`, `4 0.20`, `B 0.85`) with 1/20 gearbox + hand load | Steady wheel error ~0 without backlash hunting; clean soft fallback below `0.50 rad/s` and automatic re-lock. | `★要確認★` (see `docs/experiment-plan.md` §9) |
| **20 cm AS5600 I2C noise hardening** | Run wheel with the actual ~20 cm I2C cable; watch `E` counters (`nack= corrupt= mismatch= jump= resid= rec=`) while spinning (`4 0.30`) | No sustained `as5600Ok=false`/faults; error counters stay low; tune `sl_config.h` gates only from measured counter data. | `★要確認★` (software-only; thresholds `kI2cClockHz`, match tolerance, delta/residual gates pending 20 cm bench measurements) |

### Plan B Verified Operating Envelope (2026-12-03, `openloop_m0`, `V 8.0`, `U 1.5`)

| Motor Speed | Result | Speed Error | DC Supply Current (1 motor) | Notes |
|---|---|---|---|---|
| 2.0 rps | **PASS** (1/1) | +0.1% | 0.18 A | |
| 3.0 rps | **PASS** | +0.1% | 0.28 A | 25 s continuous (`wheel_rps` 2.94–2.97) |
| 4.0 rps | **PASS** | +0.1% | 0.47 A | |
| 5.0 rps | **PASS** | +0.5% | 0.76 A | `U 1.8` trips `OC_HARD`; keep `U <= 1.5 A` |
| 6.0 rps | **PASS** (3/3) | +0.4% | — | Recommended 6WD ceiling (~18 wheel RPM) |
| 6.5 rps | **PASS** (2/2) | +0.2% | 0.97 A | Already near 6WD 12 V 6 A budget (`6 × 0.97 A = 5.8 A`) |
| 7.0+ rps | **Unstable / FAIL** | — | — | Electrical 140–160 Hz current ripple / sync resonance (note: 8 rps BEMF is 3.08 V phase peak / 5.33 V L-L) |

### Known behaviour that looks like a fault but is not

- **Serial port reopen resets RAM overrides.** CH340 DTR toggles reset ESP32 on every new serial connection; measured `R_ph`, `Lq`, `U`, and AS5600 sign are now persisted as compile-time defaults in `sl_config.h`.
- **`3 <rps>` below 3.82 rps still spins at 3.82 rps (Plan A only).** `sl_state_machine.cpp` raises the ramp goal to `kHandoffMotorRadS` (24 rad/s) in Hybrid Observer mode; Plan B (`openloop_m0`) tracks the exact commanded speed directly.
- **`OPENLOOP_RAMP` can restart twice before `OC_HARD`.** The 4 s `kStartupTimeoutMs` retry climbs back through `ALIGN_LOCK`, which briefly re-enters the I/f ramp; that is the resync path, not a crash.
