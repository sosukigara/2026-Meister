# Hardware & Actuator Configuration — Meister 2026

> Target repository: `sosukigara/2026-Meister`
> Intended path: `docs/hardware-configuration.md`
> Last updated: 2026-12-13
> Primary references: `ros/config/meister_robot.yaml`, `docs/architecture.md`, `docs/cad-urdf-import-guide.md`, `docs/datasheets/LA8308_STS3235_summary.md`, `firmware/*`, and Akizuki Denshi product page [131227](https://akizukidenshi.com/catalog/g/g131227/).
> Per `AGENTS.md` (R4), unverified hardware details are explicitly marked **TBD** rather than guessed.

## 1. System Topology

```mermaid
flowchart TB
  subgraph PWR["Power Distribution"]
    BATT["3S LiPo Battery (Direct, No DC-DC)<br/>11.1 V nom / 12.6 V full"]
    SBC_PWR["Orange Pi 5 Max 5 V Supply<br/>Source: TBD"]
  end

  subgraph SBC["Main Compute (Orange Pi 5 Max / ROS 2 Jazzy)"]
    ROS["Nav2 / SLAM / MoveIt 2 / Vision / Web UI (:8088)"]
    SB["umeonigiri_serial_bridge"]
    FB["umeonigiri_foc_bridge"]
    IB["umeonigiri_imu_bridge"]
    LD["umeonigiri_lidar (d500_node)"]
    CAM_N["umeonigiri_vision"]
  end

  subgraph CTRL["Control & Driver Boards"]
    ESP["Main Board (ESP32-WROOM-32)<br/>firmware/main_board (0xA5 @ 115200)"]
    BUSDRV["Serial Bus Servo Driver<br/>Waveshare 25514 (Akizuki 131227)<br/>9-12.6 V, USB / UART"]
    FOC["3x MKS ESP32 FOC V2.0<br/>FRONT / MID / REAR (M0+M1)"]
  end

  subgraph ACT["Actuators"]
    WHEELS["6x Eaglepower LA8308 90KV<br/>1:20 Gear + 6x AS5600"]
    STS["FEETECH STS3235 12V Bus<br/>4WS Steer + Arm Bus Axes + Gripper"]
    PWM["High-Torque PWM Servos (50 Hz)<br/>4x Rocker-Bogie + Arm J1/J2"]
  end

  subgraph SENS["Sensors"]
    M5["M5Stack Tab5 (BMI270 IMU)<br/>/dev/ttyACM0"]
    LIDAR["LD19 / LD-D500 LiDAR<br/>/dev/ttyUSB1 @ 230400"]
    CAM["EMEET SmartCam C960<br/>/dev/video0 (Eye-in-Hand)"]
  end

  SBC_PWR --> SBC
  BATT -->|"3S Direct (9.9-12.6 V)"| BUSDRV
  BATT -->|"3S Direct (9.9-12.6 V)"| FOC
  BATT -->|"3S Direct (verify servo rating)"| PWM

  SB <-->|"USB-UART 115200"| ESP
  FB <-->|"USB x3 115200"| FOC
  IB <--|"USB CDC 115200"| M5
  LD <--|"USB-UART 230400"| LIDAR
  CAM_N <--|"USB UVC"| CAM

  ESP -->|"UART1 1 Mbps (TX27/RX13) or USB (TBD)"| BUSDRV
  BUSDRV <-->|"Half-Duplex TTL Bus (1 Mbps)"| STS
  ESP -->|"50 Hz LEDC PWM"| PWM
  FOC -->|"3-Phase FOC + I2C AS5600"| WHEELS
```

## 2. Actuator Inventory

| Subsystem | Axis / Role | Qty | Actuator Model | Driver / Control | Supply | Status / Notes |
| :--- | :--- | :---: | :--- | :--- | :---: | :--- |
| Wheel Drive (6WD) | FL, FR, ML, MR, RL, RR | 6 | Eaglepower **LA8308 90KV** (1:20 gear) | 3x MKS ESP32 FOC V2.0 (M0/M1) + 6x AS5600 | 3S LiPo direct | Confirmed; active firmware choice (`foc_rover` vs `foc_sensorless`) TBD |
| Steering (4WS) | FL, FR, RL, RR (ML/MR fixed) | 4 | FEETECH **STS3235 12V** | Waveshare 25514 (Akizuki 131227), half-duplex TTL bus | 3S LiPo direct | Confirmed model; bus IDs & `bus.enabled` TBD |
| Suspension | Rocker / Bogie axes | 4 | **DS 150 kg** servo (e.g. RDS51150) | ESP32 50 Hz LEDC PWM | 3S LiPo direct | 4 axes confirmed; L/R rocker & bogie mapping and pins TBD |
| Arm J1 | Base Yaw (Azimuth) | 1 | **150 kg** servo (tentative) | ESP32 50 Hz LEDC PWM (tentative) | 3S LiPo direct | User-reported likely 150 kg servo; verify against CAD belt-drive base |
| Arm J2 | Shoulder Pitch | 1 | **RDS51150** (150 kg) or **RDS5160** (60 kg) | ESP32 50 Hz LEDC PWM | 3S LiPo direct | Discrepancy: YAML/docs say DS 150 kg; CAD/URDF lists `P1022_RDS5160` |
| Arm J3 | Elbow Pitch | 1 | FEETECH **STS3235 12V** | Waveshare 25514 (Akizuki 131227), TTL bus | 3S LiPo direct | All serial bus servos unified on STS3235 12V |
| Arm J4 | Wrist Pitch | 1 | FEETECH **STS3235 12V** | Waveshare 25514 (Akizuki 131227), TTL bus | 3S LiPo direct | Unified on STS3235 12V |
| Gripper | Finger Open / Close | 1 or 2 | FEETECH **STS3235 12V** | Waveshare 25514 (Akizuki 131227), TTL bus | 3S LiPo direct | Discrepancy: YAML/BOM lists 2 servos; CAD/URDF models 1 geared servo |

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
| Host Interface | **UART** or **USB** (hardware half-duplex switching; `MSTE_BUS_DIR_PIN = -1`) |
| Power Input Range | **9 V – 12.6 V** (5.5 × 2.1 mm DC jack / screw terminal block) |
| Board Dimensions | 42 × 33 mm |

## 4. Compute, Control Boards & Sensors

| Component | Model / Firmware | Host Link & Port | Key Settings |
| :--- | :--- | :--- | :--- |
| Main Compute | **Orange Pi 5 Max** (RK3588, 8-core) | — | Ubuntu / ROS 2 Jazzy, RKNN NPU, Web UI `:8088` |
| Main MCU | **ESP32-WROOM-32** (`firmware/main_board/`) | USB-UART (`/dev/ttyUSB0`, CP2102N) | 115200 bps, `0xA5` binary @ 100 Hz, `MSTE_ENABLE_IMU=0`, UART1 bus TX27/RX13 |
| FOC Drive Boards (×3) | **MKS ESP32 FOC V2.0** (`foc_rover` / `foc_sensorless`) | USB × 3 (`/dev/serial/by-path/*`) | 115200 bps, FRONT/MID/REAR roles, M0/M1 dual-ch, shared EN GPIO12, INA240A2 ±3.3 A |
| IMU | **M5Stack Tab5** (BMI270, `firmware/m5stack_imu/`) | USB CDC (`/dev/ttyACM0`) | 115200 bps, `0xA5 0x84` (22 B), 50 Hz in `imu_config.h` |
| 2D LiDAR | **LD19 / LD-D500** (`umeonigiri_lidar`) | USB-UART (`/dev/ttyUSB1`) | 230400 bps, 10 Hz, 0.12–12.0 m, mounted `(-0.0577, 0.0, 0.4173) m` |
| Eye-in-Hand Camera | **EMEET SmartCam C960** (`umeonigiri_vision`) | USB UVC (`/dev/video0`) | 1920×1080@30, 90° diag (82.15° horiz) FoV, wrist offset `[-0.062, 0.0, 0.030] m` |

## 5. Power Architecture

- **Main Battery**: **3S LiPo** (nominal **11.1 V**, full charge **12.6 V**, discharge cutoff ~9.9–10.5 V; capacity and C-rating **TBD**).
- **Direct 3S Distribution (No DC-DC on Actuator Bus)**:
  - **Waveshare 25514 (Akizuki 131227) + FEETECH STS3235 12V**: Direct 3S LiPo fits cleanly inside the driver board's **9–12.6 V** rating and stays below the STS3235 **14 V** overvoltage protection threshold.
  - **3× MKS ESP32 FOC V2.0 + 6× LA8308**: Direct 3S LiPo matches the firmware's **12 V** rail configuration (`kSupplyVolts = 12.0 V`, start UVP `10.0 V`, runtime UVP `9.0 V`, OVP `14.5–16.0 V`).
  - **High-Torque PWM Servos (DS 150 kg / Arm J1–J2)**: Supplied from 3S direct — verify that the specific DS servo variant installed is rated for 12 V / 12.6 V (not a 6–8.4 V variant).
- **Compute Power (Orange Pi 5 Max)**: Separate 5 V supply (e.g., USB-C PD / power bank; exact source **TBD**).
- **Protection**: Verify main fuse / circuit breaker and emergency-stop (E-stop) switch wiring.

## 6. Mechanical Geometry (CAD-Verified)

Source: `A0000_2026マイスター_全体.STEP` / `docs/cad-urdf-import-guide.md` (ROS REP-103 meters).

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
| Serial bus servo model | `meister_robot.yaml` updated to `STS3235 12V`; CAD guide still lists `STS3215` | Align remaining CAD/URDF comments to **FEETECH STS3235 12V** |
| Arm J1 / J2 servos | J1 reported likely 150 kg; J2 listed as DS 150 kg in YAML vs `RDS5160` in CAD/URDF | Verify physical J1 & J2 servo models and 3S (12.6 V) voltage compatibility |
| Gripper servo count | YAML/BOM specifies 2 servos; CAD/URDF models 1 geared servo | Confirm physical gripper count (1 vs 2) and protocol channel mapping |
| Rocker-bogie axes | 4× DS 150 kg assumed; `base_chassis.cpp` currently drives 6 steering PWM pins only | Confirm 4-axis assignment, pinout (avoiding GPIO12 strap / pin overlaps), and protocol |
| Bus driver connection & IDs | `bus.enabled: false`; `meister_config.h` assumes ESP32 UART1 (`TX27/RX13`), IDs `1..4` steer / `5..7` arm | Confirm ESP32 UART vs Orange Pi USB host wiring and assign actual STS3235 IDs |
| Power details | 3S LiPo direct (no DC-DC) confirmed; battery capacity/C-rating & Orange Pi 5 V supply unrecorded | Record battery specs, SBC 5 V source, and fuse / E-stop wiring |
| Active FOC firmware | Both `firmware/foc_rover/` and `firmware/foc_sensorless/` exist | Designate primary production firmware and verify `kInvertM0`/`kInvertM1` per axle |
