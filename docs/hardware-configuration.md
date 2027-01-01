# Hardware & Actuator Configuration — Meister 2026

> Target repository: `sosukigara/2026-Meister`
> Intended path: `docs/hardware-configuration.md`
> Last updated: 2026-12-25
> Primary references: `ros/config/meister_robot.yaml`, `docs/architecture.md`, `docs/appendix/cad-urdf-import-guide.md`, `docs/datasheets/LA8308_STS3235_summary.md`, `firmware/*`, and Akizuki Denshi product page [131227](https://akizukidenshi.com/catalog/g/g131227/).
> Per `AGENTS.md` (R4), unverified hardware details are explicitly marked **TBD** rather than guessed.

## 1. System Topology

```mermaid
flowchart TB
  subgraph PWR["Power Distribution"]
    BATT["3S LiPo 4000mAh (XT60, Direct)<br/>11.1 V nom / 12.6 V full (40A Maxi Fuse)"]
    SBC_PWR["Orange Pi 5 Max 5 V Supply<br/>Anker Zolo 20000mAh or 8-90V->5V 5A DC-DC"]
  end

  subgraph SBC["Main Compute (Orange Pi 5 Max 8GB / ROS 2 Jazzy)"]
    ROS["Nav2 / SLAM / MoveIt 2 / Vision / Web UI (:8088)"]
    SB["umeonigiri_serial_bridge"]
    FB["umeonigiri_foc_bridge"]
    LD["umeonigiri_lidar (d500_node)"]
    CAM_N["umeonigiri_vision"]
  end

  subgraph CTRL["Control & Driver Boards"]
    ESP["Main Board (ESP32-WROOM-32)<br/>firmware/main_board (0xA5 @ 115200)"]
    BUSDRV["Serial Bus Servo Driver<br/>Waveshare 25514 (Akizuki 131227)<br/>9-12.6 V, 5 A max, UART"]
    FOC["3x MKS ESP32 FOC V2.0<br/>FRONT / MID / REAR (M0+M1)"]
  end

  subgraph ACT["Actuators"]
    WHEELS["6x Eaglepower LA8308 90KV<br/>1:20 Gear + 6x AS5600"]
    STS["FEETECH STS3235 12V Bus<br/>4WS Steer + Arm J1/J3/J4 + Gripper"]
    PWM["High-Torque PWM Servos (50 Hz)<br/>4x Rocker-Bogie (RDS51150) + Arm J2"]
  end

  subgraph SENS["Sensors"]
    BNO["GY-BNO055 IMU (I2C)<br/>SDA25 / SCL26 / ADDR 0x28"]
    LIDAR["WitMotion LD-D500 LiDAR<br/>/dev/ttyUSB1 @ 230400 (orient. TBD)"]
    CAM["EMEET SmartCam C960<br/>/dev/video0 (Wrist Only)"]
  end

  SBC_PWR --> SBC
  BATT -->|"3S Direct (9.9-12.6 V)"| BUSDRV
  BATT -->|"3S Direct (9.9-12.6 V)"| FOC
  BATT -->|"3S Direct (RDS51150 12V)"| PWM

  SB <-->|"USB Hub -> UART 115200"| ESP
  FB <-->|"USB Hub x3 460800 (sl_proto CRC-8)"| FOC
  BNO -->|"I2C (20 Hz -> 0xA5 0x83)"| ESP
  LD <--|"USB Hub -> UART 230400"| LIDAR
  CAM_N <--|"USB Hub -> UVC"| CAM

  ESP -->|"UART1 1 Mbps (TX27/RX13)"| BUSDRV
  BUSDRV <-->|"Half-Duplex TTL Bus (1 Mbps)"| STS
  ESP -->|"50 Hz LEDC PWM"| PWM
  FOC -->|"3-Phase FOC + I2C AS5600"| WHEELS
```

## 2. Actuator Inventory

| Subsystem | Axis / Role | Qty | Actuator Model | Driver / Control | Supply | Status / Notes |
| :--- | :--- | :---: | :--- | :--- | :---: | :--- |
| Wheel Drive (6WD) | FL, FR, ML, MR, RL, RR | 6 | Eaglepower **LA8308 90KV** (1:20 gear) | 3x MKS ESP32 FOC V2.0 (M0/M1) + 6x AS5600 | 3S LiPo direct | Confirmed; `foc_sensorless` (Plan B) bench-verified |
| Steering (4WS) | FL, FR, RL, RR (ML/MR fixed) | 4 | FEETECH **STS3235 12V** | Waveshare 25514 (Akizuki 131227), ESP32 UART1 (`TX27/RX13`, 1 Mbps) | 3S LiPo direct | Active (`MSTE_ENABLE_BUS_SERVO=1`); **IDs 1 (FL), 2 (FR), 3 (RL), 4 (RR)** |
| Suspension | Rocker L/R, Bogie L/R | 4 | **RDS51150** (150 kg, 270°, 12 V, waterproof, dual-shaft) | ESP32 50 Hz LEDC PWM (`GPIO 4, 21, 18, 19`) | 3S LiPo direct | Active via `kCmdRockerAngle (0x05)` & `/chassis/suspension_cmd` (`±60°`) |
| Arm J1 | Base Yaw (Azimuth) | 1 | FEETECH **STS3235 12V** | Waveshare 25514 (Akizuki 131227), TTL bus | 3S LiPo direct | Active; **STS3235 ID 5** |
| Arm J2 | Shoulder Pitch | 1 | **RDS51150** (150 kg) or **RDS5160** (60 kg) | ESP32 50 Hz LEDC PWM (`GPIO 23`) | 3S LiPo direct | Active; verify physical model (`RDS51150` vs `RDS5160`) |
| Arm J3 | Elbow Pitch | 1 | FEETECH **STS3235 12V** | Waveshare 25514 (Akizuki 131227), TTL bus | 3S LiPo direct | Active; **STS3235 ID 6** |
| Arm J4 | Wrist Pitch | 1 | FEETECH **STS3235 12V** | Waveshare 25514 (Akizuki 131227), TTL bus | 3S LiPo direct | Active; **STS3235 ID 7** |
| Gripper | Finger Open / Close | 1 | FEETECH **STS3235 12V** | Waveshare 25514 (Akizuki 131227), TTL bus | 3S LiPo direct | Active; **STS3235 ID 8** (GPIO12 strapping pin removed) |

## 3. Actuator Key Specifications

### 3.1 Wheel Drive — Eaglepower LA8308 90KV

Source: `docs/datasheets/LA8308_STS3235_summary.md`, `firmware/foc_rover/include/foc_config.h`, `firmware/foc_sensorless/include/sl_config.h`.

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| Topology / Pole Pairs | 36N40P (**20 pole pairs**) | Official PDF (Robu.in lists 36N42P; firmware confirmed 20 PP) |
| KV Rating | 90 RPM/V | Theoretical 18 motor rps @ 12 V; bench no-load plateau ~13.8 rps |
| Bench-Measured Phase Params | `R_ph = 0.074 Ω`, `Ld = 45.0 µH`, `Lq = 72.2 µH` | Y-equivalent (`sl_config.h`, measured 2026-12-03) |
| Gear Reduction | **1:20** | Motor 20 rev = Wheel 1 rev |
| Wheel Outer Diameter | **180.0 mm** (`R = 0.090 m`) | `P0038_EPDM_T10` tire on 160 mm hub (`P0064`) |
| Max Linear Speed (12 V cap) | **0.396 m/s** @ 14 motor rps (`0.70` wheel rps) | `meister_robot.yaml` (`kMaxLinearMmPerSec = 396`) |
| Wheel Encoder | **AS5600** (12-bit magnetic, I2C `0x36` @ 400 kHz) | Mounted on 1:20 wheel output shaft |

### 3.2 Serial Bus Servos — FEETECH STS3235 12V

Source: `docs/datasheets/FEETECH_STS3235_datasheet.pdf` (Edition A/0) and `docs/datasheets/LA8308_STS3235_summary.md`.

| Parameter | Specification |
| :--- | :--- |
| Operating / Nominal Voltage | 6 V – 12 V / **12 V** |
| Stall / Rated Torque (@ 12 V) | **30 kg·cm** / **10 kg·cm** |
| No-Load Speed (@ 12 V) | 0.222 s/60° (45 RPM) |
| Current (Idle / No-Load / Rated / Stall) | 6 mA / 190 mA / 900 mA / **2.7 A** |
| Position Sensor & Resolution | 12-bit magnetic encoder, **4096 steps/rev** (0.088°/step, center = 2048) |
| Serial Interface | Half-duplex async UART (8N1), 38400 bps – **1 Mbps** (default), IDs 0–253 |
| Connector | 5264-3P (2.5 mm pitch, daisy-chainable): 1=GND, 2=Vcc, 3=Signal |
| Built-in Protections | OVP > **14 V**, UVP < 4 V, OC > 2 A (2 s), Overload > 80% stall (2 s), OTP > 70 °C |
| Dimensions / Weight | 45.22 × 24.72 × 35 mm / 70.5 ± 1 g (metal case, steel gears, 1/345 ratio) |

### 3.3 Serial Bus Driver — Waveshare 25514 (Akizuki 131227)

Source: [Akizuki Denshi 131227](https://akizukidenshi.com/catalog/g/g131227/).

| Parameter | Specification |
| :--- | :--- |
| Product / Code | Waveshare Serial Bus Servo Driver Board (`25514`, Akizuki `131227`) |
| Host Interface (This Robot) | **ESP32-WROOM-32 `Serial1` (`TX27 / RX13`, 1 Mbps)** → board UART (hardware half-duplex switching; `MSTE_BUS_DIR_PIN = -1`) |
| Alternate Host Interface | USB (board supports USB/UART mode switch; not used in the main robot path) |
| Power Input Range | **9 V – 12.6 V** (3S LiPo compatible) |
| Power Connector | DC jack **5.5 mm OD × 2.1 mm ID (center-positive)** or screw terminal block |
| Board Max Current Rating | **5 A** |
| Board Dimensions | 42 × 33 mm |

**Wiring & Bus Design Notes (8× STS3235 on 1 Mbps Half-Duplex UART):**

- **Current capacity / power branching**: The Waveshare 25514 board is rated for **5 A max**, whereas each STS3235 draws up to **2.7 A at stall** (8 servos total). Do **not** pull full stall power for all 8 servos through the driver board trace. Branch `V+` / `GND` directly from the 3S LiPo in **2–3 servo groups**, and keep `DATA` + shared `GND` connected to the driver board.
- **Half-duplex throughput**: At 1 Mbps, minimize bus turnaround overhead by using **`Sync Write (0x83)`** / **`Sync Read (0x82)`**, keeping Return Delay Time (`Reg 7 = 0`), setting `Response Status Level (Reg 8) = 0` where write ACKs are unnecessary, and polling readbacks in chunks (`MSTE_BUS_READ_CHUNK = 2`).
- **Firmware compatibility**: Do not flash `roboninecom/STS32XX-Firmware` — it targets GD32F130 **STS3215** only and is incompatible with **STS3235**.

## 4. Compute, Control Boards & Sensors

| Component | Model / Firmware | Host Link & Port | Key Settings |
| :--- | :--- | :--- | :--- |
| Main Compute | **Orange Pi 5 Max** (RK3588, 8 GB RAM, WALRAM 128 GB M.2 NVMe) | **Self-powered USB Hub** | Ubuntu / ROS 2 Jazzy, RKNN NPU, Web UI `:8088` |
| Main MCU | **ESP32-WROOM-32** (`firmware/main_board/`) | USB Hub → USB-UART (`/dev/ttyUSB0`, CP2102N) | 115200 bps, `0xA5` binary @ 100 Hz, `MSTE_ENABLE_IMU=1`, UART1 bus TX27/RX13 |
| FOC Drive Boards (×3) | **MKS ESP32 FOC V2.0** (**production: `foc_sensorless`**) | USB Hub × 3 (`/dev/serial/by-path/*`) | **460800 bps**, **`sl_proto` binary CRC-8** (`protocol:=sl_proto`, ASCII fallback), FRONT/MID/REAR roles, M0/M1 dual-ch, shared EN GPIO12, INA240A2 ±3.3 A |
| IMU (Primary) | **GY-BNO055** (`hal/imu_bno055.cpp`, purchased for Meister) | ESP32 I2C (`SDA 25 / SCL 26 / ADDR 0x28`, orient./ADDR **TBD**) | NDOF @ 20 Hz, `0xA5 0x83` → `/imu/data` via `umeonigiri_serial_bridge` (`enable_m5_imu:=false`) |
| 2D LiDAR | **WitMotion LD-D500** (`umeonigiri_lidar`) | USB Hub → USB-UART (`/dev/ttyUSB1`) | 230400 bps, 10 Hz, 0.12–12.0 m, 60 klx outdoor-rated, mounted `(-0.0577, 0.0, 0.4173) m` (0° orient. **TBD**) |
| Eye-in-Hand Camera | **EMEET SmartCam C960** (`umeonigiri_vision`) | USB Hub → USB UVC (`/dev/video0`) | **Single wrist camera only**; 1920×1080@30, 90° diag (82.15° horiz) FoV, wrist offset `[-0.062, 0.0, 0.030] m` |
| Spare / Bench MCU | **ESP32-S3-DevKitC-1** (N16R8/N8R2) | — | Purchased on Amadeus; bench/spare use |

## 5. Power Architecture

- **Main Battery**: **3S LiPo 4000 mAh (XT60)** (nominal **11.1 V**, full charge **12.6 V**, discharge cutoff ~9.9–10.5 V; C-rating unstated in Amadeus memo, **TBD**; qty = 1).
- **Direct 3S Distribution (No DC-DC on Actuator Bus)**:
  - **Waveshare 25514 (Akizuki 131227) + 8× FEETECH STS3235 12V**: Direct 3S LiPo fits cleanly inside the driver board's **9–12.6 V** rating and stays below the STS3235 **14 V** overvoltage protection threshold. Because the board is rated **5 A max** (vs 2.7 A stall per servo), branch servo `V+`/`GND` directly from the 3S LiPo in 2–3 servo groups while sharing `GND` and `DATA` with the board.
  - **3× MKS ESP32 FOC V2.0 + 6× LA8308**: Direct 3S LiPo matches the firmware's **12 V** rail configuration (`kSupplyVolts = 12.0 V`, start UVP `10.0 V`, runtime UVP `9.0 V`, OVP `14.5–16.0 V`).
  - **High-Torque PWM Servos (DS 150 kg Rocker-Bogie / Arm J2)**: Supplied from 3S direct — verify that the specific DS servo variant installed is rated for 12 V / 12.6 V (not a 6–8.4 V variant).
- **Compute Power (Orange Pi 5 Max)**: Separate 5 V supply — purchased **Anker Zolo Power Bank 20000mAh** and **8–90 V → 5 V 5 A (25 W) Type-C DC-DC buck converter** (exact active choice **TBD**).
- **Protection & Switching**: Main **40 A Maxi Fuse** (`0299040.ZXNV` in `3555-2` holder); branch low-profile fuses **15 A** (`0891015.NXS`) / **5 A** (`0891005.NXS`) in PCB holders (`3557-15`), **Bourns MF-R500** (5 A PPTC). Verify final E-stop switch wiring.

### 5.1 Purchased Power, Protection, Connector & Wire BOM (Amadeus)

| Category | Part / Spec | Vendor / Code |
| :--- | :--- | :--- |
| Main / Branch Fuses | `0299040.ZXNV` (40 A 32 V Maxi, ×3) + `3555-2` holder (×2); `0891015.NXS` (15 A 58 V, ×2), `0891005.NXS` (5 A 58 V) + `3557-15` holder; `MF-R500` (5 A PPTC, ×2) | MOUSER / Akizuki `118219`, `118217`, `118223` / DigiKey |
| Protection / Switching | `TK100E06N1` (Nch MOSFET 60 V 100 A), `10A10-T` (1000 V 10 A diode), `TLP291` optocoupler, `SS-14MDP2` slide switch | Akizuki `108420`, `116298`, `115707` / Marutsu / Kyoritsu |
| Bulk / Bypass Caps | `1CUTWXZ222M0` (16 V 2200 µF low-ESR), Rubycon PX (25 V 1000 µF), 0.1 µF 50 V MLCC | Sengoku / Akizuki `117885`, `116143` |
| Connectors | `XT60U-M/F`, `XT60PW-M/F`, `XT30PW-F`, `5264-03` / `5267-03A-X` / `5263PBTL` (STS3235 2.5 mm 3P), `XH 4P/6P`, `PH 2P`, 2P terminal block | Akizuki `117953/117952`, `118156/118155`, `117948`, `102333` / Sengoku |
| Wiring | Ultra-soft silicone **AWG12** (R/B, main), **UL1015 AWG16** (R/B, branch), **UL1007 AWG22** (R/B/Y, servo), **UL1007 AWG26** (10-color signal) | Kyoritsu / Oyaide |

## 6. Mechanical Geometry (CAD-Verified)

Source: `A0000_2026マイスター_全体.STEP` / `docs/appendix/cad-urdf-import-guide.md` (ROS REP-103 meters).

| Parameter | CAD Value |
| :--- | :--- |
| Overall Footprint (L × W) | 787.5 × 447.1 mm (`robot_radius = 0.453 m`) |
| Wheelbase / Track Width | 607.5 mm (FL/FR `+0.3037`, ML/MR `-0.0004`, RL/RR `-0.3037 m`) / 342.5 mm (`y = ±0.1713 m`) |
| `base_footprint` → `base_link` | `z = 0.3026 m` (rocker main axle height) |
| Bogie Pivot (in `base_link`) | `(-0.1520, ±0.1713, -0.0500) m` (`hb = 162.6 mm` above wheel axle) |
| Arm Base Mount (from `base_footprint`) | `(0.0419, 0.0, 0.2481) m` |
| Arm Link Lengths (`z0, l1, l2, l3`) | `131.0 mm` (`J1=46.9 + J2=84.1`), `286.0 mm`, `280.5 mm`, `117.2 mm` (workspace max `r = 0.54 m`) |
| Onboard Rear Trash Bin | `120 × 214 × 78 mm` (`x ∈ [-0.211, -0.091]`, `y ∈ [-0.107, 0.107]`, `z ∈ [0.343, 0.421] m`) |

## 7. Codebase Discrepancies & Open Verification Checklist

The following items currently conflict across repository files or remain **TBD** on physical hardware and should be resolved before enabling full real-robot operation:

| Area | Current State in Repo | Action Needed |
| :--- | :--- | :--- |
| Serial bus servo model | `meister_robot.yaml` & `main_board` firmware unified on `STS3235 12V` (`MSTE_ENABLE_BUS_SERVO=1`) | Verify physical servo IDs (`1..4` steer, `5` J1, `6` J3, `7` J4, `8` gripper) and midpoint calibration (`addr 40 = 128`) |
| Arm J2 servo | J2 (`GPIO 23`) configured for 50 Hz PWM (`1000–2000 µs`); J1 moved to STS3235 `ID 5` | Verify physical J2 servo model (`RDS51150` vs `RDS5160`) and 3S (12.6 V) voltage compatibility |
| Gripper servo count | Driven via STS3235 `ID 8` (`kOpenTenths = 600`, `kCloseTenths = 0`) | Tune `Gripper::kOpenTenths` / `kCloseTenths` on physical fingers |
| Rocker-bogie axes | 4× DS 150 kg on `GPIO 4, 21, 18, 19` (`[rocker_l, rocker_r, bogie_l, bogie_r]`, `±60°`, GPIO 5 strapping pin avoided) via `0x05` | Verify L/R sign and mechanical zero (`1500 µs`) on hardware |
| Power details | 3S LiPo **4000 mAh (XT60)** direct confirmed via Amadeus; C-rating & active Orange Pi 5 V choice (`Anker Zolo 20000mAh` vs `8–90 V -> 5 V 5 A DC-DC`) unrecorded | Record battery C-rating, chosen SBC 5 V source, and E-stop switch wiring |
| Active FOC firmware | Production unified on **`foc_sensorless` @ `460800 bps` + `sl_proto` binary CRC-8** (default in `foc_bridge` & `real_robot.launch.py`) | Verify `kInvertM0`/`kInvertM1` per axle and AS5600 sign on physical chassis |
