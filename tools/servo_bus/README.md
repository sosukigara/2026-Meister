# Waveshare 25514 direct-PC servo bench tool

FEETECH STS serial bus servos can be driven directly from this PC through a
Waveshare 25514 (Bus Servo Adapter A) without flashing the ESP32. The tool is
intended for wiring checks, position sweeps, and multi-servo simultaneous-load
experiments.

## Setup

- Waveshare 25514 jumper cap: **B (USB control)**
- USB-C cable from the board to the PC (the board exposes a CH343 serial port)
- Servo power: 9-12.6 V on the DC5521 jack or the green screw terminal
- USB does not power the servos
- Serial format: 1,000,000 bps, 8N1
- Servo bus current must stay below the board rating of **5 A**; branch servo
  power directly from the battery in 2-3 groups for high-current tests

The tool requires `pyserial` (already used by the other Python bench tools).

## Commands

```bash
# Probe IDs (auto-detects the CH343 port, or pass --port)
python3 tools/waveshare25514.py scan --port /dev/serial/by-id/<CH343-port>

# Telemetry for discovered servos
python3 tools/waveshare25514.py info --port /dev/serial/by-id/<CH343-port>
python3 tools/waveshare25514.py info --port /dev/ttyUSB0 --ids 1-8 --json

# One synchronized move (without --yes it only prints the plan)
python3 tools/waveshare25514.py move --port /dev/ttyUSB0 --ids 1-4 --delta 10 --yes

# Absolute angle move, then release torque
python3 tools/waveshare25514.py move --port /dev/ttyUSB0 --ids 1 \
  --angle 180 --wait 1.0 --torque-off --yes

# Interactive arm zero calibration (default IDs 5,6,7: J1, J3, J4)
# Releases torque -> align arm straight up (+Z) -> press Enter to write Reg 40 = 128
python3 tools/waveshare25514.py zero --port /dev/ttyUSB0

# Compute software offsets for ros/config/meister_robot.yaml without writing EEPROM
python3 tools/waveshare25514.py zero --port /dev/ttyUSB0 --soft-offset

# Calibrate steering servos (IDs 1-4)
python3 tools/waveshare25514.py zero --port /dev/ttyUSB0 --ids 1-4
```

### Simultaneous servo sweep

`sweep` reads the present position of every selected servo, holds that position,
enables torque, and then sends low/high targets to all servos in one Sync Write
frame per leg. It records voltage, temperature, load, current, status, and
position error, and stops when a fault or battery threshold is reached.

```bash
# Use the first 8 discovered servos, 5 round trips, 20 degrees each side
python3 tools/waveshare25514.py sweep --port /dev/ttyUSB0 --count 8 --yes

# Explicit IDs with CSV telemetry
python3 tools/waveshare25514.py sweep --port /dev/ttyUSB0 --ids 1-16 \
  --delta 15 --cycles 5 --period 1.0 --csv /tmp/servo_sweep.csv --yes
```

On abort, or when the sweep finishes with `--hold-torque` unset, the tool sends
torque-off to the selected IDs. Keep the area clear and start with a low servo
count before increasing it.

## Useful options

| Option | Meaning |
|---|---|
| `--ids 1-4,6` | Explicit ID list or ranges |
| `--count N` | Sweep the first N discovered IDs |
| `--delta DEG` | Half-angle around the present position |
| `--cycles N` | Number of low/high round trips |
| `--period S` | Time for each low/high leg |
| `--speed VALUE` | Goal speed register; 0 means servos' maximum speed |
| `--accel VALUE` | Acceleration register; 0 means maximum acceleration |
| `--torque-limit PERCENT` | Optional torque limit (register 48) |
| `--min-voltage V` | Abort threshold; use 0 to disable |
| `--max-temp C` | Abort temperature |
| `--position-tolerance STEPS` | Steps counted as reaching the target |
| `--csv PATH` | Write per-servo, per-leg telemetry |

## Expected bus limit

The protocol allows IDs 0-253 (broadcast 254), but the 25514 board is rated for 5 A total. An
STS3235 draws about 0.19 A at no load, 0.9 A at rated load, and can reach 2.7 A
at stall. The practical simultaneous count is therefore a power, wiring, and
thermal question, not a protocol question. `sweep` reports the limiting event
(voltage, temperature, status, ack error, or timeout) and the per-servo maximum
values needed to choose a safe count.

## Verification state

Protocol encoding, echo filtering, telemetry scaling, CLI gating, sweep control,
and CSV output are covered by `tools/tests/test_servo_bus.py` with an in-memory
STS simulator. A physical board/servo run has not been performed yet
(2026-12-25: no USB serial device was connected).
