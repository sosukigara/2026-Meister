#!/usr/bin/env python3
"""PC serial client for FEETECH STS servos through a Waveshare 25514.

Examples:
    python3 tools/waveshare25514.py scan --port /dev/ttyUSB0
    python3 tools/waveshare25514.py info --port /dev/ttyUSB0
    python3 tools/waveshare25514.py move --port /dev/ttyUSB0 --ids 1 --delta 10 --yes
    python3 tools/waveshare25514.py sweep --port /dev/ttyUSB0 --ids 1-8 --yes

Requires pyserial. The Waveshare 25514 jumper must be in the B (USB) position,
and the servo rail must have its own 9-12.6 V supply.
"""

from __future__ import annotations

import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from servo_bus.cli import main

if __name__ == "__main__":
    raise SystemExit(main())
