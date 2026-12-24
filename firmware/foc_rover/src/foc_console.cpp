#include "foc_console.h"

#include <cmath>

#include "foc_config.h"
#include "foc_protocol.h"

FocConsole::FocConsole(FocDrive& drive0, FocDrive& drive1, FocBoard& board)
    : drive0_(drive0), drive1_(drive1), board_(board),
      guard_(foc_cfg::kSharedEnablePin) {}

FocDrive& FocConsole::drive(uint8_t ch) { return ch == 1 ? drive1_ : drive0_; }

void FocConsole::begin() {
  Serial.println(F("#FOE drive console ready. ? for help."));
  Serial.print(F("#ROLE "));
  Serial.println(foc_cfg::kRoleName);
  Serial.print(F("#VERSION "));
  Serial.println(foc_cfg::kFirmwareVersion);
  Serial.print(F("#VIN "));
  Serial.println(board_.vinVolts(), 2);
  Serial.println(F("#CH 0 (M command selects the channel; M0 = left, M1 = right)"));
  Serial.println(F("#Gate: S stops BOTH channels and clears a fault. No holding brake."));
  Serial.println(F("#SAFE P=20; L<=2.5A (def 1.0A) OC=2.95A/50ms HARD=3.15A/5ms TOT=5.8A/100ms W<=12rps"));
  Serial.println(F("#SAFE Dual-channel M0+M1 enabled; SVPWM + non-blocking UART + Id desync guard."));
  Serial.println(F("#SAFE C is required for closed loop; S clears a fault."));
  Serial.println(F("#SF lines are SimpleFOC diagnostics; all other '#' lines are one-shot."));
  Serial.println(foc::kCsvHeader);
  const uint32_t now = millis();
  last_telemetry_ms_ = now;
  last_iol_ms_ = now;
  guard_.begin();
}

void FocConsole::pollSerialRx() {
  // Non-blocking byte-by-byte parser: never stalls loopFOC() waiting for '\n'.
  constexpr size_t kMaxRxBytesPerLoop = 64;
  size_t rx_count = 0;
  while (rx_count < kMaxRxBytesPerLoop && Serial.available() > 0) {
    const int c = Serial.read();
    if (c < 0) break;
    ++rx_count;
    if (c == '\r') continue;
    if (c == '\0') {
      rx_overflow_ = true;
      continue;
    }
    if (c == '\n') {
      if (rx_overflow_) {
        rx_len_ = 0;
        rx_overflow_ = false;
        Serial.println(F("#ERR line too long"));
        return;
      }
      rx_buf_[rx_len_] = '\0';
      rx_len_ = 0;
      dispatch(foc::classify(rx_buf_));
      return;  // handle at most one command per loop() to keep FOC latency bounded
    }
    if (rx_len_ + 1 < kRxBufCap) {
      rx_buf_[rx_len_++] = static_cast<char>(c);
    } else {
      rx_overflow_ = true;
    }
  }
}

void FocConsole::poll() {
  if (guard_.tripped()) {
    drive0_.emergencyStop();
    drive1_.emergencyStop();
    if (!fault_reported_) {
      Serial.println(F("#GUARD main loop stalled, gates off. S to clear."));
      fault_reported_ = true;
    }
  }
  pollSerialRx();
  serviceTelemetry();
}

void FocConsole::stopBoth(bool clear_fault) {
  // Disarm before blocking calibration/initFOC so the guard doesn't drop ENABLE mid-align.
  guard_.disarm();
  total_oc_db_.reset();
  if (clear_fault) {
    drive0_.clearFault();
    drive1_.clearFault();
  }
  drive0_.stop();
  drive1_.stop();
}

bool FocConsole::prepareMotion(uint8_t ch) {
  FocDrive& other = drive(static_cast<uint8_t>(ch ^ 1));
  if (other.faulted()) {
    Serial.println(F("#ERR sibling channel fault latched, S to clear"));
    return false;
  }
  if (foc_cfg::kOneChannelAtATime && other.enabled()) {
    stopBoth(false);
  }
  return true;
}

void FocConsole::dispatch(const foc::Request& req) {
  switch (req.cmd) {
    case foc::Command::kNone:
      return;
    case foc::Command::kError:
      Serial.println(F("#ERR bad line, send ?"));
      return;
    case foc::Command::kHelp:
      printHelp();
      return;
    case foc::Command::kStop:
      stopBoth(true);
      guard_.clearTrip();
      fault_reported_ = false;
      Serial.println(F("#STOP both"));
      return;
    case foc::Command::kRole:
      Serial.print(F("#ROLE "));
      Serial.println(foc_cfg::kRoleName);
      return;
    case foc::Command::kCalibrate:
      stopBoth(false);
      drive(selected_).calibrate();
      return;
    case foc::Command::kDiagnose:
      stopBoth(false);
      drive(selected_).diagnose();
      return;
    case foc::Command::kProbeCurrent:
      stopBoth(false);
      drive(selected_).probeCurrents();
      return;
    default:
      break;
  }

  if (!req.has_arg) {
    Serial.println(F("#ERR bad line, send ?"));
    return;
  }

  if (req.cmd == foc::Command::kSelectChannel) {
    if (req.arg != std::floor(req.arg) || req.arg < 0.0f || req.arg > 1.0f) {
      Serial.println(F("#ERR M needs 0 or 1"));
      return;
    }
    selected_ = static_cast<uint8_t>(req.arg);
    Serial.print(F("#CH "));
    Serial.println(selected_);
    return;
  }

  bool ok = false;
  switch (req.cmd) {
    case foc::Command::kSetCurrentLimit:
      if (req.arg <= 0.0f) {
        Serial.println(F("#ERR L needs a positive current"));
        return;
      }
      ok = drive(selected_).setCurrentLimit(req.arg);
      break;
    case foc::Command::kSetAlignVoltage:
      if (req.arg <= 0.0f) {
        Serial.println(F("#ERR Z needs a positive voltage"));
        return;
      }
      stopBoth(false);
      ok = drive(selected_).setAlignVoltage(req.arg);
      break;
    case foc::Command::kSetPolePairs:
      if (!foc::validPolePairsArg(req.arg)) {
        Serial.println(F("#ERR P needs an integer 1-50"));
        return;
      }
      stopBoth(false);
      ok = drive(selected_).setPolePairs(static_cast<int>(req.arg));
      break;
    case foc::Command::kSetOpenLoopVoltage:
      if (req.arg <= 0.0f) {
        Serial.println(F("#ERR V needs a positive voltage"));
        return;
      }
      ok = drive(selected_).setOpenLoopVoltage(req.arg);
      break;
    case foc::Command::kTorque:
      if (!prepareMotion(selected_)) return;
      ok = drive(selected_).commandTorque(req.arg);
      break;
    case foc::Command::kVelocity:
      if (!prepareMotion(selected_)) return;
      ok = drive(selected_).commandVelocity(req.arg);
      break;
    case foc::Command::kAngle:
      if (!prepareMotion(selected_)) return;
      ok = drive(selected_).commandAngle(req.arg);
      break;
    case foc::Command::kOpenLoop:
      if (!prepareMotion(selected_)) return;
      ok = drive(selected_).commandOpenLoopVelocity(req.arg);
      break;
    default:
      break;
  }

  // Only emit the generic gated error for closed-loop commands; open-loop prints its own.
  const bool needs_closed_loop =
      req.cmd == foc::Command::kTorque || req.cmd == foc::Command::kVelocity ||
      req.cmd == foc::Command::kAngle || req.cmd == foc::Command::kSetAlignVoltage;
  if (!ok && needs_closed_loop && !drive(selected_).ready() &&
      !drive(selected_).faulted()) {
    Serial.print(F("#ERR closed loop gated (P/C/no encoder) on "));
    Serial.println(drive(selected_).name());
  }
}

void FocConsole::printHelp() {
  Serial.println(F("#HELP M <0|1>   select channel (0 = M0/left, 1 = M1/right)"));
  Serial.println(F("#HELP C         recalibrate selected channel (needs AS5600 + magnet MD=1)"));
  Serial.println(F("#HELP L <amps>  closed-loop current limit, 0.1-2.5, default 1.0"));
  Serial.println(F("#HELP Z <volts> alignment voltage, 0.10-0.40, default 0.30"));
  Serial.println(F("#HELP T <torque> torque mode (closed loop)"));
  Serial.println(F("#HELP W <rps>   velocity mode |rps|<=12. W 0 = ACTIVE BRAKING"));
  Serial.println(F("#HELP A <rad>   angle mode |rad|<=100"));
  Serial.println(F("#HELP O <rps>   SENSORLESS velocity |rps|<=5, 10 s run then 10 s cooldown"));
  Serial.println(F("#HELP P <pairs> set pole pairs 1-50; pre-set to 20 (40 magnets)"));
  Serial.println(F("#HELP V <volts> open-loop voltage, 0.10-0.40, default 0.30"));
  Serial.println(F("#HELP D         current-sense/winding diagnosis (2 s cooldown)"));
  Serial.println(F("#HELP I         per-phase current split probe A/B/C (~2:1 ratio check, 2 s cooldown)"));
  Serial.println(F("#HELP S         STOP BOTH + clear fault. This is the only stop."));
  Serial.println(F("#HELP R         report board role (#ROLE FRONT/MID/REAR)"));
  Serial.println(F("#HELP ?         this help"));
  Serial.println(F("#HELP"));
  Serial.println(F("#HELP WARN 1: INA240A2 sub-3.3A clip protection: L<=2.5A, OC=2.95A/50ms, HARD=3.15A/5ms, total=5.8A/100ms."));
  Serial.println(F("#HELP WARN 2: Always use a 5-6 A inline fuse + current-limited supply on bench."));
  Serial.println(F("#HELP WARN 3: Verify shunt marking is R010 (10 mohm), not R001."));
  Serial.println(F("#HELP WARN 4: M0/M1 share GPIO12 ENABLE; both can run together, any stop/fault stops both."));
  Serial.println(F("#HELP WARN 5: W/T/A are deadman commands; resend at >=5 Hz or the axle stops."));
}

void FocConsole::serviceTelemetry() {
  guard_.feed();
  if (drive0_.enabled() || drive1_.enabled()) {
    guard_.arm();
  } else {
    guard_.disarm();
  }

  const bool was_en0 = drive0_.enabled();
  const bool was_en1 = drive1_.enabled();
  drive0_.poll();
  if (was_en0 && !drive0_.enabled() && drive1_.enabled()) {
    drive1_.stop();
  }
  drive1_.poll();

  // M0/M1 share GPIO12 ENABLE: if one channel timed out and dropped ENABLE, sync-stop its sibling
  // so software enabled state never diverges from hardware gate state.
  if (was_en1 && !drive1_.enabled() && drive0_.enabled()) {
    drive0_.stop();
  }

  const uint32_t now = millis();

  // Combined 2-channel board thermal/current guard (leaky debounce resists 6th-harmonic ripple dips).
  if (drive0_.enabled() && drive1_.enabled()) {
    const float total_i = drive0_.phaseCurrentMax() + drive1_.phaseCurrentMax();
    const bool over = !std::isfinite(total_i) || total_i >= foc_cfg::kTotalBoardOcTripAmps;
    if (total_oc_db_.update(now, over, foc_cfg::kTotalBoardOcTripMs)) {
      drive0_.emergencyStop();
      drive1_.emergencyStop();
      total_oc_db_.reset();
      Serial.print(F("#OC_TOTAL board current trip, I_tot="));
      Serial.print(total_i, 2);
      Serial.println(F(" A"));
    }
  } else {
    total_oc_db_.reset();
  }

  if (drive0_.faulted() || drive1_.faulted()) {
    if (!fault_reported_) {
      drive0_.emergencyStop();
      drive1_.emergencyStop();
      guard_.disarm();
      Serial.println(F("#FAULT latched. S to clear."));
      fault_reported_ = true;
    }
  } else if (!drive0_.enabled() && !drive1_.enabled()) {
    fault_reported_ = false;
  }

  // 2 Hz phase current monitor during open-loop runs (no active current limit).
  if (static_cast<uint32_t>(now - last_iol_ms_) >= 500u) {
    last_iol_ms_ = now;
    if (drive0_.openLoopActive() && drive0_.enabled() && Serial.availableForWrite() >= 24) {
      Serial.print(F("#IOL0 "));
      Serial.print(drive0_.phaseCurrentMax(), 2);
      Serial.println(F(" A"));
    }
    if (drive1_.openLoopActive() && drive1_.enabled() && Serial.availableForWrite() >= 24) {
      Serial.print(F("#IOL1 "));
      Serial.print(drive1_.phaseCurrentMax(), 2);
      Serial.println(F(" A"));
    }
  }

  if (static_cast<uint32_t>(now - last_telemetry_ms_) < foc_cfg::kTelemetrySlotMs) return;
  last_telemetry_ms_ = now;

  // Interleave M0 and M1 (10 ms apart = 50 Hz per channel) so each ~65 B row fits in the
  // 128 B ESP32 UART TX FIFO without ever blocking loopFOC().
  const uint8_t ch = next_telemetry_ch_;
  next_telemetry_ch_ ^= 1u;
  FocDrive& d = drive(ch);
  if (d.enabled() || foc_cfg::kTelemetryWhileDisabled) printRow(ch, d, now);
}

void FocConsole::printRow(uint8_t ch, FocDrive& d, uint32_t now_ms) {
  char row[foc::kCsvRowCap];
  const size_t len = foc::formatCsvRow(row, sizeof(row), now_ms * 0.001f, ch,
                                       d.angleForTelemetry(), d.shaftVelocityRps(),
                                       d.currentQ(), d.modeCode(), d.currentD(),
                                       d.voltageQ(), d.voltageD());
  if (len == 0 || len >= sizeof(row) ||
      Serial.availableForWrite() < static_cast<int>(len + 2)) {
    return;
  }
  Serial.println(row);
}
