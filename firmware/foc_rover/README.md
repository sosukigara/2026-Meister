# FOC drive — Unified Rover & Bench Firmware (MKS ESP32 FOC V2.0 + LA8308 90KV @ 12 V)

One source, three binaries for the 6-wheel rover: **FRONT / MID / REAR**. Each **MKS ESP32 FOC V2.0** board drives the two **LA8308 90KV** wheels of one axle (**M0 = left, M1 = right**) simultaneously on a **12 V** supply rail.

On **2026-12-02**, the former bench-only `firmware/foc_test/` project was unified into `firmware/foc_rover/` (bringing over the 12 V LA8308 speed/current envelope, 10 ms `OC_SAT` debounce, 30 rad/s² accel ramp, bare-ACK AS5600 health check, and `I` 3-phase current split probe, plus simultaneous M0/M1 dual-channel drive).

**Status: bench bring-up / hardened v0.4.0.** AS5600 is in use on both buses: each channel auto-detects its sensor at boot via the CONF write ACK. The closed-loop path is compiled and gated until `C` succeeds. Pole pairs are pre-set to 20 (40 magnets). Boot alignment is off: `C` is an explicit command.

## Target Hardware & Known / Unverified Parameters

| Item | Value | Status |
|---|---|---|
| Board | **MKS ESP32 FOC V2.0**, 2ch, 12–24 V (operated at **12 V**) | 一次情報: official repo (`MKS-ESP32-FOC-V2.0`) / schematic |
| Motor | **Eaglepower LA8308 90KV** | 一次情報: `docs/datasheets/LA8308_datasheet.pdf` |
| Supply rail | **12 V** (6 A bench envelope; start gate 10 V, runtime sag gate 9 V / 500 ms) | user / measured 2026-11-09 |
| Motor ratings | 22 A continuous, 900 W, 6S–12S, 0.186 Ω line-to-line, 24 V idle 0.6 A | 販売店スペック [Robu.in](https://robu.in/product/eaglepower-la-8308-kv90-motor/) |
| Measured phase path | **~0.14 Ω** (0.30 V drew 2.13 A on 2026-11-09); **~830 rpm (~13.8 rps) no-load plateau at 12 V** | 実測 (2026-11-09) |
| Board current | 12 A total peak, ~6 A/ch with cooling | 販売店記載。連続 6 A×2 は **✗ 未検証** |
| Firmware current cap | `L` 0.1–**4.0 A** (default **1.0 A**), closed-loop OC **5.0 A / 50 ms**, hard trip **5.6 A / 5 ms**, board total **8.0 A / 100 ms** | Strict sub-6 A multi-layer protection below 6 A/ch burnout |
| Current sense | INA240A2, 10 mΩ, gain 50 (`M0`: GPIO39/36, `M1`: GPIO35/34), centered PWM (`modulation_centered = 1`) | 一次情報: official V2.0 example / schematic |
| Shunt marking | `R010` (10 mΩ) expected | **★要確認★** 実機の刻印。`R001` なら全読みが 10 倍ずれる |
| PWM / ENABLE pins | `M0`: 32/33/25, `M1`: 26/27/14, shared `ENABLE`: **GPIO12** | 一次情報: official V2.0 example。片 ch だけ HW disable 不可 |
| Pole pairs | **20 (40 magnets, 36N40P)** | 一次情報 PDF (36N40P) + ODrive 事例。実機の磁石数も要確認 |
| AS5600 I2C | `M0`: bus 0 (SDA19/SCL18), `M1`: bus 1 (SDA23/SCL5), 0x36 @ 400 kHz | 起動時に CONF 書込 ACK で自動検出、実行中は裸 ACK で死活監視 |
| VIN sense | GPIO13, divider ratio `8.5` | 一次情報: official V2.0 example |
| PlatformIO / Libs | `espressif32@6.9.0` (Arduino-ESP32 2.0.17) + `askuric/Simple FOC@2.2.1` | 固定必須（core 3.x / SimpleFOC 2.4.x は非互換） |

## Firmware Safety Envelope (v0.4.0 — Sub-6 A & Anti-Desync)

- `L <amps>`: 0.1–**4.0 A**, default **1.0 A** (can be set before or after `C`; 33% margin below 6 A burnout).
- `Z <volts>` / `V <volts>`: 0.10–**0.50 V**, default 0.30 V (~2.13 A measured at 0.30 V; 0.50 V ≈ 3.57 A max).
- `O`: |rev/s| ≤ 5 (sensorless bench cap, 10 s run / 10 s cooldown). `W`: |rev/s| ≤ **12** (headroom below ~13.8 rps 12 V plateau; **25 rad/s²** accel ramp).
- **Dynamic speed-aware Vq ceiling**: `min(10.5 V, |vel_rps| × 0.75 + 2.2 V)` with `PID_current_d.limit = 2.0 V`, `PID_current_{q,d}.output_ramp = 500 V/s`, and `driver.voltage_limit = 11.0 V` (keeps EG2133 high-side bootstrap caps charged and prevents 12 V standstill spikes).
- **Strict sub-6 A overcurrent guards**: open loop **3.5 A / 100 ms**; closed loop **5.0 A / 50 ms**; hard fast backstop **5.6 A / 5 ms**; combined M0 + M1 board total **8.0 A / 100 ms**.
- **Anti-desync protections**: SpaceVectorPWM (+15.5% voltage headroom), `motion_downsample = 4`, `LPF_velocity.Tf = 10 ms`, **100% non-blocking UART RX/TX** (interleaved 10 ms slots, `availableForWrite()` check so `loopFOC()` never stalls), AS5600 `STATUS` (`0x0B`) magnet check (`MD=1` required before `C`), and real-time `|Id| > 2.5 A / 150 ms` `DESYNC` fault latch.
- Closed loop: `W`/`T`/`A` are deadman commands (500 ms). Start gate requires **VIN ≥ 10 V**; runtime sag < 9 V / 500 ms, AS5600 NACK ×3, or current-sense loss latches `#FAULT`.
- Heartbeat guard: if the main loop stops feeding for 500 ms, a timer ISR drops the shared GPIO12 ENABLE pin directly.
- **Dual-channel M0 + M1 drive**: both channels can run simultaneously (`kOneChannelAtATime = false`). Because M0/M1 share GPIO12 ENABLE, any stop (`S`), timeout (`TIMEOUT`/`CMD_TIMEOUT`), or fault stops **both** channels on the axle to keep hardware and software states synchronized. Blocking operations (`C`, `Z`, `D`, `I`, `P`) also stop both channels first.
- Faults latch. Only `S` clears a fault.

## Build & Test

```bash
cd firmware/foc_rover
pio run -e foc_front -e foc_mid -e foc_rear
pio test -e native
```

## Flash (one board at a time)

The three boards are identical, so `/dev/ttyUSB0..2` can reorder. Record each board's physical path once:

```bash
ls -l /dev/serial/by-path/
```

Fill the commented `upload_port` / `monitor_port` lines in `platformio.ini` for that role, or pass `--upload-port` explicitly:

```bash
pio run -e foc_front -t upload --upload-port /dev/serial/by-path/...
```

Never flash all three with one `pio run -t upload` while they are plugged in together; the `#ROLE` print at boot is meant to catch a mis-flash.

## Bench Bring-Up & Spin Test

1. Wheels off the ground. 12 V current-limited supply, fuse in series (the board has **no reverse-polarity protection**).
2. Open the monitor (`115200` baud) before powering 12 V if possible; opening the port resets the ESP32. Turning on 12 V afterward is supported without rebooting.
3. Confirm boot logs: `#ROLE`, `#VIN` (~12 V once powered), `#M0/#M1 SHUNT 0.010`, `POLE_PAIRS 20 (confirmed)`.
4. Select channel (`M 0` or `M 1`) and run `O 1` (0.30 V). Watch `#IOL0`/`#IOL1` (expected ~2.1 A on LA8308). Stop with `S` (10 s cooldown).
5. Run `I` to check the 3-phase current split (`CUR_DRIVE_A/B/C`): with all 3 phases wired, the driven phase should read ~2× the return phase. A ratio near 1 indicates a loose phase wire (`MOT: Align error!`).
6. Run `C` to align with AS5600 (`CAL_OK`). Then `L 1.0`, `W 1`, `W 3`, `W 5`, `W 8`, `W 12` (resend at ≥5 Hz, or use `python3 tools/foc_spin_test.py --port /dev/serial/by-path/<board> --channel 1`).

## Commands

| Command | Effect |
|---|---|
| `M 0` / `M 1` | Select M0 (left) / M1 (right) for the following commands |
| `O <rev/s>` | Sensorless open-loop velocity, \|rev/s\| ≤ 5 (10 s run / 10 s cooldown) |
| `V <volts>` | Open-loop voltage, 0.10–0.60 V (default 0.30 V) |
| `P <pairs>` | Set pole pairs 1–50 for the selected channel; pre-set to 20 (40 magnets) |
| `C` | Recalibrate the selected channel (needs AS5600; stops both channels first) |
| `L <amps>` | Closed-loop current limit, 0.1–4.0 A (default 1.0 A; works before or after `C`) |
| `W <rev/s>` | Closed-loop velocity, \|rev/s\| ≤ 12 (`W 0` is active braking, not stop) |
| `T <torque>` / `A <rad>` | Closed-loop torque / angle (\|rad\| ≤ 100) |
| `Z <volts>` | Alignment voltage, 0.10–0.60 V; re-runs alignment |
| `D` | Current-sense / winding plausibility diagnosis at open-loop voltage (2 s cooldown) |
| `I` | 3-phase individual current probe A/B/C (~2:1 split check for wiring/shunt, 2 s cooldown) |
| `S` | **STOP both channels + clear a latched fault** |
| `?` | Help |

Telemetry is 50 Hz, up to two CSV rows per board:

```
#t_s,ch,mech_rad,vel_rps,iq_a,mode,id_a,vq_v,vd_v
```

`#IOL0` / `#IOL1` print measured phase current at 2 Hz during open-loop runs. SimpleFOC `MOT:` lines are prefixed `#SF`.

## 6-Wheel Rover Architecture (3 Boards × 2 Channels @ 12 V)

```
PC (ROS 2)
 ├─ USB ─ FOC #1 (M0/M1) ─ front L / R
 ├─ USB ─ FOC #2 (M0/M1) ─ mid   L / R
 └─ USB ─ FOC #3 (M0/M1) ─ rear  L / R
```

- **Link budget**: Three USB links at 115200 bps (11520 B/s). Two motors at 50 Hz ≈ 140 B × 50 = 7000 B/s (61%). 100 Hz requires 460800 bps. Set Linux `ttyUSB` `latency_timer` to 1 ms and use one thread or non-blocking I/O per link.
- **USB enumeration**: Pin boards with `/dev/serial/by-path/` (hub physical port) and verify `#ROLE` at startup before arming.
- **Power & ground**: Three boards + 6 LA8308 motors share the **12 V** bus with a fuse and bulk capacitor per board, star ground to avoid PWM return current on USB GND, and a **hard E-stop** cutting the 12 V contactor.
- **PC side**: `umeonigiri_serial_bridge` currently assumes a single serial port; splitting `/cmd_vel` across MSTE (steering/arm) + 3 FOC links needs a dedicated multi-link node that stops all 3 boards if any link drops.

## Verification Status

- Native unit tests (`foc_limits` + `foc_protocol`): verified after v0.3.0 unification.
- Hardware dual-channel M0+M1 spin, 12 V loaded thermal test, shunt `R010` marking, physical magnet count, per-role `kInvertM0/M1`: **✗ 未検証** (verify on hardware before ground driving).
