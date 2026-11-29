# LA8308 KV90 & FEETECH STS3235 12V Datasheet Summary

## 1. Eaglepower LA8308 KV90 (Brushless Outrunner Motor)

- **Official Datasheet PDF (5 pages)**: [LA8308 Official Datasheet PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf)
- **Product Page**: [Robu.in — Eaglepower LA 8308 KV90](https://robu.in/product/eaglepower-la-8308-kv90-motor/)

### 1.1 Basic Specifications (PDF Page 1 & Robu.in)

| Parameter | Specification | Source |
|---|---|---|
| Model / Application | LA8308 (multicopter / VTOL drone) | [PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf) |
| KV Rating | 90 RPM/V (PDF covers 90 / 160 / 180 / 205) | [PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf) |
| Slot / Pole Configuration | 36N40P (PDF) / 36N42P (Robu.in) | [PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf) / [Robu.in](https://robu.in/product/eaglepower-la-8308-kv90-motor/) |
| Weight | 336 g | [PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf) |
| Stator Core Size | φ83 × 8 mm | [PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf) |
| Outer Dimensions | φ91.7 × 28.5 mm | [PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf) |
| Shaft Diameter | IN: φ15 mm / OUT: φ3 mm | [PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf) |
| Lead Wire Length | 100 mm | [PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf) |
| Magnet Wire Temp Rating | 200 °C | [PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf) |
| Coil Hi-Pot Test | 600 V / 5 s | [PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf) |
| Dynamic Balance | ≤ 10 mg | [PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf) |
| Supported Battery | 6S–12S LiPo | [Robu.in](https://robu.in/product/eaglepower-la-8308-kv90-motor/) |
| Max Continuous Power / Current | 900 W / 22 A | [Robu.in](https://robu.in/product/eaglepower-la-8308-kv90-motor/) |
| No-Load Current | 0.6 A @ 24 V | [Robu.in](https://robu.in/product/eaglepower-la-8308-kv90-motor/) |
| Internal Resistance | 0.186 Ω | [Robu.in](https://robu.in/product/eaglepower-la-8308-kv90-motor/) |

Note: The PDF does not include mounting-hole drawings or temperature data from load testing ([PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf)).

### 1.2 KV90 Load Test Data (PDF Page 2, Sea Level / ES-2024X Test Bench)

#### (1) LA8308 KV90 + UF2788 (27" Propeller)

- Conditions: ESC **EP-40A (6S–12S)** / Battery **12S** / Recommended single-axis takeoff weight **2.5–3.5 kg** / Max thrust **6.9 kg** / Max power **1096 W** ([PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf))

| Throttle (%) | Voltage (V) | Thrust (g) | Current (A) | Speed (RPM) | Power (W) | Efficiency (g/W) | Torque (N·m) |
|---|---|---|---|---|---|---|---|
| 40% | 46.10 | 1516 | 2.22 | 1764 | 102.34 | 14.81 | 0.45 |
| 45% | 46.07 | 1927 | 3.10 | 1990 | 142.82 | 13.49 | 0.56 |
| 50% | 46.08 | 2383 | 4.29 | 2204 | 197.68 | 12.05 | 0.70 |
| 55% | 46.01 | 2791 | 5.29 | 2391 | 243.39 | 11.47 | 0.81 |
| 60% | 46.02 | 3214 | 6.72 | 2567 | 309.25 | 10.39 | 0.94 |
| 65% | 46.01 | 3539 | 7.84 | 2709 | 360.72 | 9.81 | 1.04 |
| 70% | 45.98 | 3995 | 9.45 | 2879 | 434.51 | 9.19 | 1.18 |
| 75% | 45.99 | 4449 | 11.29 | 3049 | 519.23 | 8.57 | 1.32 |
| 80% | 45.92 | 4925 | 13.19 | 3198 | 605.68 | 8.13 | 1.46 |
| 85% | 45.93 | 5406 | 15.46 | 3356 | 710.08 | 7.61 | 1.62 |
| 90% | 45.89 | 5898 | 18.05 | 3510 | 828.31 | 7.12 | 1.77 |
| 95% | 45.87 | 6379 | 20.69 | 3647 | 949.05 | 6.72 | 1.92 |
| 100% | 45.83 | 6902 | 23.92 | 3790 | 1096.25 | 6.30 | 2.07 |

#### (2) LA8308 KV90 + UF2560 (25" Propeller)

- Conditions: ESC **EP-40A (6S–12S)** / Battery **12S** / Recommended single-axis takeoff weight **2.5–3.2 kg** / Max thrust **6.2 kg** / Max power **1030 W** ([PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf))

| Throttle (%) | Voltage (V) | Thrust (g) | Current (A) | Speed (RPM) | Power (W) | Efficiency (g/W) | Torque (N·m) |
|---|---|---|---|---|---|---|---|
| 40% | 46.06 | 1318 | 1.97 | 1772 | 90.74 | 14.53 | 0.41 |
| 45% | 46.10 | 1673 | 2.90 | 1998 | 133.69 | 12.51 | 0.52 |
| 50% | 46.09 | 2072 | 3.96 | 2219 | 182.52 | 11.35 | 0.64 |
| 55% | 46.06 | 2444 | 4.98 | 2406 | 229.38 | 10.65 | 0.76 |
| 60% | 46.04 | 2838 | 6.29 | 2583 | 289.59 | 9.80 | 0.88 |
| 65% | 46.03 | 3156 | 7.32 | 2724 | 336.94 | 9.37 | 0.98 |
| 70% | 46.01 | 3594 | 8.87 | 2898 | 408.11 | 8.81 | 1.11 |
| 75% | 45.95 | 3971 | 10.53 | 3074 | 483.85 | 8.21 | 1.24 |
| 80% | 45.95 | 4420 | 12.44 | 3230 | 571.62 | 7.73 | 1.39 |
| 85% | 45.97 | 4873 | 14.68 | 3387 | 674.84 | 7.22 | 1.53 |
| 90% | 45.89 | 5371 | 17.09 | 3539 | 784.26 | 6.85 | 1.68 |
| 95% | 45.85 | 5786 | 19.32 | 3678 | 885.82 | 6.53 | 1.83 |
| 100% | 45.82 | 6221 | 22.49 | 3833 | 1030.49 | 6.04 | 1.97 |

#### (3) LA8308 KV90 + UF3080 (30" Propeller)

- Conditions: ESC **EP-40A (6S–12S)** / Battery **12S** / Recommended single-axis takeoff weight **2.8–3.8 kg** / Max thrust **7.3 kg** / Max power **1528 W** ([PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf))

| Throttle (%) | Voltage (V) | Thrust (g) | Current (A) | Speed (RPM) | Power (W) | Efficiency (g/W) | Torque (N·m) |
|---|---|---|---|---|---|---|---|
| 40% | 46.05 | 1946 | 3.02 | 1670 | 139.07 | 13.99 | 0.65 |
| 45% | 46.07 | 2387 | 4.26 | 1871 | 196.26 | 12.16 | 0.80 |
| 50% | 46.06 | 2853 | 5.67 | 2056 | 261.16 | 10.92 | 0.97 |
| 55% | 46.06 | 3334 | 7.36 | 2226 | 339.00 | 9.83 | 1.14 |
| 60% | 46.01 | 3829 | 9.05 | 2380 | 416.39 | 9.20 | 1.29 |
| 65% | 45.99 | 4327 | 10.90 | 2522 | 501.29 | 8.63 | 1.47 |
| 70% | 45.92 | 4768 | 12.67 | 2640 | 581.81 | 8.20 | 1.62 |
| 75% | 45.93 | 5290 | 15.32 | 2785 | 703.65 | 7.52 | 1.79 |
| 80% | 45.85 | 5822 | 18.23 | 2956 | 835.85 | 6.97 | 1.98 |
| 85% | 45.88 | 6276 | 21.53 | 3027 | 987.80 | 6.35 | 2.14 |
| 90% | 45.81 | 6692 | 24.85 | 3128 | 1138.38 | 5.88 | 2.29 |
| 95% | 45.75 | 7087 | 28.60 | 3219 | 1308.45 | 5.42 | 2.44 |
| 100% | 45.69 | 7355 | 33.46 | 3293 | 1528.79 | 4.81 | 2.54 |

### 1.3 Reference: Other KV Variants (KV160 / KV180 / KV205) Max Summary (PDF Pages 3–5)

All measured with ESC **ES-80A (3S–6S)** and a **6S** battery ([PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/4UKhBJwtWMp35PvTdlFD3DlaVNh96I4Ui4rT5iiE.pdf)).

| KV | Propeller | Single-Axis Takeoff Weight | 100% Thrust (g) | 100% Current (A) | 100% Power (W) | 100% Speed (RPM) | 100% Torque (N·m) |
|---|---|---|---|---|---|---|---|
| KV160 | UF2995 (29") | 2.5–3.5 kg | 6065 | 43.54 | 971.81 | 2979 | 2.03 |
| KV160 | UF3080 (30") | 2.5–3.5 kg | 5918 | 43.24 | 966.85 | 2973 | 2.06 |
| KV180 | UF2995 (29") | 2.5–3.5 kg | 6435 | 54.19 | 1207.90 | 3171 | 2.17 |
| KV180 | UF2788 (27") | 2.5–3.2 kg | 6036 | 43.42 | 970.44 | 3581 | 1.85 |
| KV180 | UF2560 (25") | 2.5–3.0 kg | 5353 | 40.45 | 906.08 | 3669 | 1.71 |
| KV205 | UF2560 (25") | 2.5–3.5 kg | 6320 | 54.54 | 1219.51 | 3878 | 2.02 |
| KV205 | UC2880 (28") | 3.0–4.0 kg | 7256 | 69.28 | 1537.32 | 3364 | 2.39 |
| KV205 | UF2788 (27") | 2.7–3.5 kg | 7033 | 57.46 | 1283.08 | 3819 | 2.12 |

---

## 2. FEETECH STS3235 12V (Serial Bus Servo)

- **Official Datasheet PDF (8 pages, Edition A/0, 2021-11-19)**: [STS3235_datasheet.pdf](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf)
- **Product Pages**: [Switch Science — FEETECH STS3235](https://www.switch-science.com/products/8200) / [FEETECH Official](https://www.feetechrc.com/12v-30kg-metal-shell-metal-tooth-iron-core-motor-magnetic-coding-double-shaft-ttl-series-steering-gear)

### 2.1 Environmental, Certification & Reliability (PDF Pages 3 & 6)

| Parameter | Specification | Source |
|---|---|---|
| Operating / Storage Temp | -20 °C to 60 °C / -30 °C to 80 °C | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Standard Test Environment | 25 °C ± 5 °C / 65% ± 10% RH | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Compliance | EMC: Yes / RoHS: Yes (ASTM F963, EN71, FCC, REACH: No) | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Load Life Test | > 100,000 cycles (±60° swing at 1/5 stall torque) | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Motor / Servo Acoustic Noise | 45 ± 5 dB / 65 ± 5 dB (at 30 cm, 12 V) | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Waterproof | No | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |

### 2.2 Electrical Characteristics (PDF Page 3)

| Parameter | Specification | Source |
|---|---|---|
| Operating / Nominal Voltage | 6 V – 12 V / 12 V | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| No-Load Speed | 0.222 sec/60° (45 RPM) @ 12 V | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Current (Idle / No-Load / Rated / Stall) | 6 mA / 190 mA / 900 mA / 2.7 A (@ 12 V) | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Rated / Peak Stall Torque | 10 kg·cm / 30 kg·cm (417.35 oz·in) @ 12 V | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Motor Resistance / Kt | 1.0 Ω / 11 kg·cm/A | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |

### 2.3 Mechanical Specifications & Package Contents (PDF Pages 4, 6–7)

| Parameter | Specification | Source |
|---|---|---|
| Dimensions | 45.22 × 24.72 × 35 mm (36.5 mm total height w/ shaft; top +3.4 mm, bottom +4.1 mm) | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Weight | 70.5 ± 1 g | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Case / Gears / Bearings / Motor | Aluminum alloy / steel gears / ball bearings / iron-core motor | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Gear Ratio / Backlash | 1/345 / gear backlash ≤ 0.5° (horn play 0°) | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Output Spline / Horn Screw | 25T (OD 5.9 mm), M3 × 6 machine screw, continuous rotation | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Position Sensor | 12-bit magnetic encoder (360°, no mechanical contact) | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Case Mounting & Rear Shaft | Top 4-M2.0 (20.5 mm width pitch), 12.5 mm from end to shaft center, rear shaft φ6 | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Included Metal Horn (6061T6 anodized) | OD φ19.95 mm, 4-M3 (PCD φ14 mm), boss φ9 mm (top: 25T brass spline, ID φ3.2 / bottom: ID φ6.05), ±0.03 mm tol | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |
| Package Contents | Servo, manual, 3P cable (15 cm), 3× black metal brackets, 2× round horns, screw/nut kit | [PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf) |

### 2.4 Communication, Control, Protection & Wiring (PDF Pages 4–5, 8)

- **Connector & Pinout**: 5264-3P (2.5 mm pitch, 15 cm cable, dual-port daisy chain). Pin 1: GND (Black/G), Pin 2: Vcc (Red/V), Pin 3: Signal/TTL (Blue/S) ([PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf)).
- **Serial Interface**: Half-duplex async serial (8N1), 38400 bps – 1 Mbps (default 1 Mbps), ID 0–253, max 1 ms position update rate, signal High 2 V–5 V / Low 0.0 V–0.45 V ([PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf)).
- **Half-Duplex Conversion Circuit (PDF Page 8)**: Uses SN74LVC1G126 + SN74LVC1G125 and PNP transistor Q1 to combine TXD/RXD onto the half-duplex DATA line ([PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf)).
- **Angle, Control & Feedback**: PID control, center 180° (2048), resolution 0.088° (360°/4096), CW direction (0→4096, configurable), one-key midpoint calibration (write 128 to address 40). Feedback reports load, position, speed, input voltage, current, and temperature ([PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf)).
- **Operating Modes (4)**:
  - Mode 0 (Angle servo, default): 0–360° absolute position control
  - Mode 1 (Closed-loop velocity motor): maintains target speed under varying load
  - Mode 2 (Open-loop velocity motor): speed drops as load increases
  - Mode 3 (Step): relative step move from current position
  - Multi-turn mode: ±7 turns absolute position at full resolution (turn count resets on power-off; resolution scaling can double turn range) ([PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf)).
- **Electronic Protections**:
  - Overload: trips when >80% stall torque persists for 2 s (cleared by resending position command; configurable)
  - Overcurrent: cuts output when >2 A persists for 2 s (cleared by resending position command; configurable)
  - Overvoltage / Undervoltage: trips above 14 V or below 4 V (auto-recovers in normal range; configurable)
  - Overtemperature: cuts torque output above 70 °C ([PDF](https://pages.switch-science.com/comparison/files/feetech/serial-sts/STS3235_datasheet.pdf)).