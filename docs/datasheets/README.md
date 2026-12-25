# Hardware Datasheets (Primary Sources)

> Created: 2026-11-22. Stores reference datasheets backing physical hardware specifications.
> Numeric constants themselves have their single source of truth in the `robot:` section of `ros/config/meister_robot.yaml`.

## Index

| File | Description | Source |
|---|---|---|
| `LA8308_datasheet.pdf` | Official Eaglepower LA8308 (KV90 / 160 / 180 / 205) datasheet and load-test tables (5 pages) | Vendor mirror via Robu.in |
| `FEETECH_STS3235_datasheet.pdf` | Official FEETECH **STS3235 12V** specification, Edition A/0 (8 pages) | Switch Science datasheet mirror |
| `FEETECH_STS3215_specification.pdf` | Official FEETECH **STS3215 7.4V** specification, Edition A/0 (8 pages) | feetechrc.com |
| `FEETECH_serial_servo_tutorial.pdf` | FEETECH serial servo tutorial (12 pages) | feetechrc.com |
| `LA8308_STS3235_summary.md` | Summary of the key points from the PDFs above | Project notes |

## Important: Datasheet Model vs. Actual Hardware

- The current robot configuration (`ros/config/meister_robot.yaml`) and firmware treat all bus servos as **FEETECH STS3235 12V**.
- A legacy hardware note (2026-11-22) mentioned **STS3225 12V** for steering; the repo has since unified on **STS3235 12V** (driven via Waveshare 25514 / Akizuki 131227). Still verify the physical servo labels on the robot before relying on model-specific torque/current/gear figures.
- The STS3235 12V and STS3215 7.4V PDFs are on hand. The register map is not in the STS3235 PDF; addresses below come from the official FEETECH wiki STS memory table.
- STS3215 is a 7.4V model and **cannot be used on a 12 V rail**.

## Verified Facts from Primary Sources (Cross-Checked Against Code)

| Item | Value | Source |
|---|---|---|
| STS electronic resolution | 360° / 4096 = **0.088°/step** | STS3235 datasheet 7-8 |
| STS center position | 180° = **2048** | STS3235 datasheet |
| STS serial format | Half-duplex async serial, 8N1 (no parity) | STS3235 datasheet 7-2 |
| Baud rate range | 38400 bps – 1 Mbps (**default 1 Mbps**) | STS3235 datasheet 7-4 |
| Position update rate | Up to 1 ms | STS3235 datasheet |
| Connector | 5264-3P, 1=GND / 2=Vcc / 3=Signal (daisy-chainable) | STS3235 datasheet |
| LA8308 configuration | 36N40P (40 poles = **20 pole pairs**, KV=90 per PDF) | LA8308 datasheet |
| LA8308 rated battery | 6S–12S LiPo (PDF load test run at 12S = 46 V) | LA8308 datasheet / Robu.in |
| LA8308 phase-to-phase resistance | 0.186 Ω (KV90 product page) | Robu.in |
| STS3215 supply voltage | 4–7.4 V (**cannot be used on a 12 V rail**) | STS3215 datasheet 5-7 |

### Code Cross-Check Results

- `feetech_sts_registers.h` defines `kStepsPerRev = 4096` (360° mode) and `kEndianness = kLittle`, which match the primary datasheet.
- The STS3235 datasheet (pages 4–5) does not contain the register table. EEPROM/SRAM addresses are taken from the official FEETECH wiki **STS memory table** (<https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-sts/>): ID=5, Baud=6, Max/Min voltage limit=14/15, Torque enable=40, Acceleration=41, Goal position=42–43, PWM open-loop speed=44–45, Running speed=46–47, Torque limit=48–49, Lock flag=55, Present position=56–57, Present speed=58–59, Present load=60–61, Present voltage=62, Present temperature=63. (`kRegisterMapVerified=true` refers to these addresses; confirm on the physical servo bus before relying on EEPROM writes.)
- `ros/config/meister_robot.yaml` sets `bus.baud: 1000000`, matching the 1 Mbps default, though actual hardware servo baud configuration remains unverified until read from the physical bus.

## 12 V Operation Notes (LA8308)

The LA8308 is a 6S–12S (22–46 V) drone motor whose datasheet load tests were conducted at 46 V, whereas the rover uses a **3S LiPo direct / 12 V rail** with **MKS ESP32 FOC V2.0** boards (`firmware/foc_rover/` / `firmware/foc_sensorless/`). At 12 V, **KV90** is **18 rev/s** theoretically at the motor shaft (**~13.8 rev/s / ~830 rpm measured no-load plateau on 2026-11-09**), matching the **14 rev/s** motor-shaft cap (`kMaxLinearMmPerSec = 396`). Through the **1:20** reduction and **180 mm** CAD-verified wheels (`R = 0.090 m`):
- Theoretical no-load (18.0 motor rps): **0.90** wheel rps → **0.509 m/s**
- Firmware cap (14.0 motor rps): **0.70** wheel rps → **0.396 m/s**
- Measured no-load plateau (~13.8 motor rps): **0.69** wheel rps → **0.390 m/s**

Loaded torque, continuous current draw, and thermal margin at 12 V remain subject to bench validation (see `firmware/foc_rover/README.md`).
