#include <Arduino.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "sl_board.h"
#include "sl_control_math.h"
#include "sl_config.h"
#include "sl_drive.h"
#include "sl_guard.h"
#include "sl_protocol.h"

namespace {

#if FOC_DUAL_CHANNEL
constexpr int kNumChannels = 2;
SlBoard board0(sl_cfg::kM0Pins.i2c_bus, sl_cfg::kM0Pins.i2c_sda, sl_cfg::kM0Pins.i2c_scl, true);
SlBoard board1(sl_cfg::kM1Pins.i2c_bus, sl_cfg::kM1Pins.i2c_sda, sl_cfg::kM1Pins.i2c_scl, false);
SlDrive drive0(board0, sl_cfg::kM0Pins, 0);
SlDrive drive1(board1, sl_cfg::kM1Pins, 1);
int selected_ch = 0;
sl_ctrl::LeakyDebounce total_oc_db;

SlBoard& activeBoard() { return (selected_ch == 0) ? board0 : board1; }
SlDrive& activeDrive() { return (selected_ch == 0) ? drive0 : drive1; }
int activeChannelIdx() { return selected_ch; }
bool peerActive() { return (selected_ch == 0) ? drive1.enabled() : drive0.enabled(); }

void stopAllDrives() {
  drive0.stop();
  drive1.stop();
  digitalWrite(sl_cfg::kSharedEnablePin, LOW);
}

void clearAllFaults() {
  drive0.clearFault();
  drive1.clearFault();
  total_oc_db.reset();
}

void emergencyStopAll(const char* reason, uint8_t fault_code = sl_proto::kFaultExternal) {
  digitalWrite(sl_cfg::kSharedEnablePin, LOW);
  drive0.emergencyStop(reason, fault_code);
  drive1.emergencyStop(reason, fault_code);
}
#else
constexpr int kNumChannels = 1;
SlBoard board0(sl_cfg::kActivePins.i2c_bus, sl_cfg::kActivePins.i2c_sda, sl_cfg::kActivePins.i2c_scl,
               true);
SlDrive drive0(board0, sl_cfg::kActivePins, FOC_ACTIVE_CHANNEL);

SlBoard& activeBoard() { return board0; }
SlDrive& activeDrive() { return drive0; }
int activeChannelIdx() { return 0; }
bool peerActive() { return false; }

void stopAllDrives() { drive0.stop(); }
void clearAllFaults() { drive0.clearFault(); }
void emergencyStopAll(const char* reason, uint8_t fault_code = sl_proto::kFaultExternal) {
  drive0.emergencyStop(reason, fault_code);
}
#endif

SlGuard guard(sl_cfg::kSharedEnablePin);

char rx_buf[64] = {};
size_t rx_len = 0;
bool rx_overflow = false;
bool telem_on = true;
bool bridge_cmd_active[kNumChannels] = {};
uint32_t last_bridge_cmd_ms[kNumChannels] = {};
sl_proto::StreamDecoder bin_decoder;
bool binary_telem = false;
uint32_t last_bin_telem_ms = 0;
uint32_t last_debug_telem_ms = 0;
constexpr uint32_t kDebugTelemetryPeriodMs = 20;
uint16_t debug_tx_drop = 0;
uint8_t bin_tx_seq = 0;
bool fault_reported[kNumChannels] = {};

void clearAllBridgeCmdActive() {
  for (int i = 0; i < kNumChannels; ++i) bridge_cmd_active[i] = false;
}

void printHelp() {
#if FOC_DUAL_CHANNEL
  Serial.print(F("#ROLE "));
  Serial.println(sl_cfg::kRoleName);
#if USE_SENSORLESS_OBSERVER
  Serial.println(F("#HELP 2ch Hybrid Sensorless FOC + 1/20 Wheel AS5600 (umeonigiri_foc_bridge compatible)"));
#else
  Serial.println(F("#HELP 2ch Plan B FOC + 1/20 Wheel AS5600 (umeonigiri_foc_bridge compatible)"));
#endif
  Serial.println(F("#  M <0|1>      : Select channel M0 (left) or M1 (right)"));
  Serial.println(F("#  C            : Calibrate / align current sense on selected channel"));
  Serial.println(F("#  W <m_rps>    : Bridge motor-rps target (500 ms deadman, AS5600 guard ON)"));
#else
  Serial.println(F("#HELP 1ch Hybrid Sensorless / Plan B FOC + 1/20 Wheel AS5600 (12V 6A guarded)"));
#endif
  Serial.println(F("#  1            : Step 1 - Current-sense zero-offset & 3-phase split probe"));
  Serial.println(F("#  2 [V]        : Step 2 - characteriseMotor(V) R/Lq + auto tuneCurrentController (0.22V, max 0.30V)"));
  Serial.println(F("#  3 <m_rps>    : Step 3 - No-load motor spin test (outer AS5600 loop OFF)"));
  Serial.println(F("#  4 <w_rps>    : Step 4 - Wheel velocity control (outer AS5600 guard + odom + 12V6A cap ON)"));
  Serial.println(F("#  S            : STOP all channels & clear latched fault"));
  Serial.println(F("#  A [Hz]       : Auto-tune current PI from measured loopFOC() Hz (or explicit Hz)"));
  Serial.println(F("#  B <A>        : Set per-motor DC bus current cap (0.5-3.0 A; 0.85 for 6WD 12V 6A, 2.5 bench)"));
  Serial.println(F("#  P <pp>       : Set pole pairs (20 or 21)"));
  Serial.println(F("#  R <ohm>      : Set phase resistance [ohm]"));
  Serial.println(F("#  H <mH>       : Set phase inductance [mH]"));
  Serial.println(F("#  K <kv>       : Set KV rating [rpm/V]"));
  Serial.println(F("#  L <A>        : Set phase current limit (0.5-2.5 A)"));
  Serial.println(F("#  V <V>        : Set voltage limit (1.0-8.0 V, default 5.5 V)"));
  Serial.println(F("#  U <A>        : Set max low-speed I/f current (0.5-2.2 A, default 1.5 A)"));
  Serial.println(F("#  D <V>        : Set observer dead-time voltage compensation (0.00-0.60 V, default 0.20 V)"));
  Serial.println(F("#  G <rad/s>    : Set Active-Flux Ortega norm-correction gain (100-5000, default 1200)"));
  Serial.println(F("#  X            : Run 6-vector Pulse IPD initial rotor angle probe"));
  Serial.println(F("#  J            : Auto-identify flux linkage (KV) & dead-time (D) using AS5600 no-load spin"));
  Serial.println(F("#  Q            : Save current channel calibration/tuning to ESP32 NVS"));
  Serial.println(F("#  Y            : Clear current channel NVS (restore compile defaults on reboot)"));
  Serial.println(F("#  E            : Read independent wheel AS5600 status & angle"));
  Serial.println(F("#  Z            : Reset wheel AS5600 odometry to 0 rad"));
  Serial.println(F("#  F            : Flip wheel AS5600 sign (use if 1/20 gear stage reverses direction)"));
  Serial.println(F("#  T            : Toggle continuous 20 Hz telemetry stream"));
  Serial.println(F("#  ?            : Print help & parameters"));
#if FOC_DUAL_CHANNEL
  Serial.println(F("#CSV t_s,ch,mech_rad,vel_rps,iq_a,mode"));
#else
  Serial.println(F("#CSV t_s,state,cmd_m_rps,obs_m_rps,wheel_rad,wheel_rps,iq,id,vq,ipeak,trim,phase_deg,ibus_a,ilim_a,flux_mwb,dist_v"));
#endif
}

void handleLine(const char* line) {
  while (*line == ' ' || *line == '\t') ++line;
  if (*line == '\0') return;
  const char cmd = (*line >= 'a' && *line <= 'z') ? static_cast<char>(*line - 'a' + 'A') : *line;
  const char* arg = line + 1;
  while (*arg == ' ' || *arg == '\t') ++arg;
  const bool has_arg = (*arg != '\0');
  char* endptr = nullptr;
  const float val = has_arg ? strtof(arg, &endptr) : 0.0f;
  const char* trail = endptr;
  if (trail != nullptr) {
    while (*trail == ' ' || *trail == '\t') ++trail;
  }
  const bool valid_num =
      has_arg && (endptr != arg) && (trail != nullptr && *trail == '\0') && std::isfinite(val);
  if (has_arg && !valid_num) {
    Serial.print(F("#ERR invalid number: "));
    Serial.println(arg);
    return;
  }

  switch (cmd) {
    case 'S':
      clearAllBridgeCmdActive();
      stopAllDrives();
      clearAllFaults();
      guard.disarm();
      guard.clearTrip();
      Serial.println(F("#STOPPED"));
      break;
    case 'M':
#if FOC_DUAL_CHANNEL
      if (!has_arg || val != std::floor(val) || val < 0.0f || val > 1.0f) {
        Serial.println(F("#ERR usage: M <0|1>"));
      } else {
        selected_ch = static_cast<int>(val);
      }
#else
      Serial.println(F("#NOTE 1ch build ignores M"));
#endif
      break;
    case 'C':
      clearAllBridgeCmdActive();
      guard.disarm();
      stopAllDrives();
      activeDrive().calibrateCurrentSense();
      break;
    case 'W':
      if (!has_arg) {
        Serial.println(F("#ERR usage: W <motor_rps>"));
      } else if (fabsf(val) * 6.28318530718f < 0.5f) {
        clearAllBridgeCmdActive();
        stopAllDrives();
      } else if (activeDrive().runBridgeMotorRps(val, peerActive())) {
        const int ch = activeChannelIdx();
        bridge_cmd_active[ch] = true;
        last_bridge_cmd_ms[ch] = millis();
      } else {
        clearAllBridgeCmdActive();
        stopAllDrives();
      }
      break;
    case '1':
    case 'I':
      clearAllBridgeCmdActive();
      guard.disarm();
      stopAllDrives();
      activeDrive().runStep1CurrentSenseCheck();
      break;
    case '2':
      clearAllBridgeCmdActive();
      guard.disarm();
      stopAllDrives();
      activeDrive().runStep2CharacteriseMotor(has_arg ? val : sl_cfg::kCharVoltageDefaultV);
      break;
    case '3':
      if (!has_arg) {
        Serial.println(F("#ERR usage: 3 <motor_rps>"));
      } else if (activeDrive().runStep3NoLoadMotorRps(val, peerActive())) {
        const int ch = activeChannelIdx();
        bridge_cmd_active[ch] = (fabsf(val) * 6.28318530718f) >= 0.5f;
        last_bridge_cmd_ms[ch] = millis();
      }
      break;
    case '4':
      if (!has_arg) {
        Serial.println(F("#ERR usage: 4 <wheel_rps>"));
      } else if (activeDrive().runStep4WheelRps(val, peerActive())) {
        const int ch = activeChannelIdx();
        bridge_cmd_active[ch] =
            (fabsf(val) * sl_cfg::kGearRatio * 6.28318530718f) >= 0.5f;
        last_bridge_cmd_ms[ch] = millis();
      }
      break;
    case 'A':
      activeDrive().autoTuneCurrentController(has_arg ? val : 0.0f);
      break;
    case 'B':
      if (has_arg) activeDrive().setMaxBusCurrent(val);
      break;
    case 'P':
      if (!has_arg || val != std::floor(val) || val < 1.0f || val > 50.0f) {
        Serial.println(F("#ERR usage: P <1-50>"));
      } else {
        activeDrive().setPolePairs(static_cast<int>(val));
      }
      break;
    case 'R':
      if (has_arg) activeDrive().setResistance(val);
      else {
        Serial.print(F("#ROLE "));
        Serial.println(sl_cfg::kRoleName);
      }
      break;
    case 'H':
      if (has_arg) activeDrive().setInductanceMilliHenry(val);
      break;
    case 'K':
      if (has_arg) activeDrive().setKvRating(val);
      break;
    case 'L':
      if (has_arg) activeDrive().setCurrentLimit(val);
      break;
    case 'V':
      if (has_arg) activeDrive().setVoltageLimit(val);
      break;
    case 'U':
      if (has_arg) activeDrive().setOpenLoopCurrent(val);
      break;
    case 'D':
      if (has_arg) activeDrive().setDeadTimeVolts(val);
      break;
    case 'G':
      if (has_arg) activeDrive().setOrtegaGain(val);
      break;
    case 'X':
      clearAllBridgeCmdActive();
      guard.disarm();
      stopAllDrives();
      activeDrive().runPulseIpd(true);
      break;
    case 'J':
      clearAllBridgeCmdActive();
      guard.disarm();
      stopAllDrives();
      activeDrive().runIdentifyFluxAndDeadTime();
      break;
    case 'Q':
      activeDrive().saveCalibrationToNvs();
      break;
    case 'Y':
      activeDrive().clearCalibrationNvs();
      break;
    case 'E':
      activeBoard().updateWheelEncoder(millis());
      activeDrive().printEncoderStatus();
      break;
    case 'Z':
      activeDrive().resetOdometry();
      break;
    case 'F':
      activeBoard().setInvertWheelEncoder(!activeBoard().invertWheelEncoder());
      Serial.print(F("#AS5600_INVERT "));
      Serial.println(activeBoard().invertWheelEncoder() ? 1 : 0);
      break;
    case 'T':
      telem_on = !telem_on;
      drive0.setTelemetryEnabled(telem_on);
#if FOC_DUAL_CHANNEL
      drive1.setTelemetryEnabled(telem_on);
#endif
      break;
    case '?':
      drive0.printStatus();
#if FOC_DUAL_CHANNEL
      drive1.printStatus();
#endif
      printHelp();
      break;
    default:
      Serial.print(F("#ERR unknown cmd: "));
      Serial.println(cmd);
      break;
  }
}

void sendFaultEvent(int ch, uint8_t code, float peak_a, float vin_v) {
  sl_proto::FaultEvent ev;
  ev.ch = static_cast<uint8_t>(ch);
  ev.fault_code = code;
  ev.peak_ma = sl_proto::ampsToMilliampsSaturated(peak_a);
  ev.vin_mv = sl_proto::scaledToMilliSaturated(vin_v);
  ev.uptime_ms = millis();
  uint8_t buf[sl_proto::kMaxFrameSize];
  const size_t n = sl_proto::EncodeFaultEvent(buf, sizeof(buf), bin_tx_seq++, ev);
  if (n > 0) Serial.write(buf, n);
}

void handleBinaryFrame(const sl_proto::Frame& f) {
  binary_telem = true;
  switch (f.type) {
    case sl_proto::kCmdDualVel: {
      sl_proto::DualVelCommand cmd;
      if (!sl_proto::DecodeDualVel(f, &cmd)) return;
      const bool arm = (cmd.flags & sl_proto::kCmdDualVelArm) != 0;
      const float m0 = static_cast<float>(cmd.m0_rps_x100) * 0.01f;
      const float m1 = static_cast<float>(cmd.m1_rps_x100) * 0.01f;
      if (!arm
#if FOC_DUAL_CHANNEL
          || fabsf(m0) < 0.01f || fabsf(m1) < 0.01f
#else
          || fabsf(m0) < 0.01f
#endif
      ) {
        // One channel stopping means the whole axle stops (shared torque/straight-line safety).
        stopAllDrives();
        clearAllBridgeCmdActive();
        return;
      }
#if FOC_DUAL_CHANNEL
      const bool ok0 = drive0.runBridgeMotorRps(m0, drive1.enabled());
      const bool ok1 = drive1.runBridgeMotorRps(m1, drive0.enabled());
      if (!ok0 || !ok1) {
        stopAllDrives();
        clearAllBridgeCmdActive();
        return;
      }
      bridge_cmd_active[0] = true;
      last_bridge_cmd_ms[0] = millis();
      bridge_cmd_active[1] = true;
      last_bridge_cmd_ms[1] = millis();
#else
      if (activeDrive().runBridgeMotorRps(m0, false)) {
        bridge_cmd_active[0] = true;
        last_bridge_cmd_ms[0] = millis();
      }
#endif
      break;
    }
    case sl_proto::kCmdConfig: {
      sl_proto::ConfigCommand cfg;
      if (!sl_proto::DecodeConfig(f, &cfg)) return;
      drive0.setPowerProfile(cfg.power_profile);
#if FOC_DUAL_CHANNEL
      drive1.setPowerProfile(cfg.power_profile);
#endif
      if (cfg.bus_lim_ma > 0) {
        const float bus_a = static_cast<float>(cfg.bus_lim_ma) * 0.001f;
        drive0.setMaxBusCurrent(bus_a);
#if FOC_DUAL_CHANNEL
        drive1.setMaxBusCurrent(bus_a);
#endif
      }
      if (cfg.phase_lim_ma > 0) {
        const float phase_a = static_cast<float>(cfg.phase_lim_ma) * 0.001f;
        drive0.setCurrentLimit(phase_a);
#if FOC_DUAL_CHANNEL
        drive1.setCurrentLimit(phase_a);
#endif
      }
      break;
    }
    case sl_proto::kCmdEstop: {
      bool engage = false;
      uint8_t reason = 0;
      if (!sl_proto::DecodeEstop(f, &engage, &reason)) return;
      if (engage) {
        clearAllBridgeCmdActive();
        emergencyStopAll("CMD_ESTOP");
      } else {
        clearAllFaults();
        guard.clearTrip();
        guard.disarm();
      }
      break;
    }
    case sl_proto::kCmdCalib: {
      sl_proto::CalibOp op;
      uint8_t mask = 0;
      if (!sl_proto::DecodeCalib(f, &op, &mask)) return;
      clearAllBridgeCmdActive();
      guard.disarm();
      stopAllDrives();
      const auto runCalibration = [&](SlDrive& drive, uint8_t channel) {
        bool ok = false;
        switch (op) {
          case sl_proto::kCalibCurrentSense: ok = drive.calibrateCurrentSense(); break;
          case sl_proto::kCalibStep2: ok = drive.runStep2CharacteriseMotor(sl_cfg::kCharVoltageDefaultV); break;
          case sl_proto::kCalibIdFlux: ok = drive.runIdentifyFluxAndDeadTime(); break;
          case sl_proto::kCalibSaveNvs: ok = drive.saveCalibrationToNvs(); break;
          default: return;
        }
        sl_proto::CalibAck ack{static_cast<uint8_t>(op), channel, static_cast<uint8_t>(ok ? 0 : 1), 0, 0};
        uint8_t out[sl_proto::kMaxFrameSize];
        const size_t n = sl_proto::EncodeCalibAck(out, sizeof(out), bin_tx_seq++, ack);
        if (n > 0) Serial.write(out, n);
      };
#if FOC_DUAL_CHANNEL
      if (sl_proto::calibrationMaskIncludes(mask, 0)) runCalibration(drive0, 0);
      if (sl_proto::calibrationMaskIncludes(mask, 1)) runCalibration(drive1, 1);
#else
      if (sl_proto::calibrationMaskIncludes(mask, 0)) runCalibration(drive0, 0);
#endif
      break;
    }
    default:
      break;
  }
}

void pollSerial() {
  constexpr size_t kMaxRxBytesPerLoop = 64;
  size_t rx_count = 0;
  while (rx_count < kMaxRxBytesPerLoop && Serial.available() > 0) {
    const int raw = Serial.read();
    if (raw < 0) break;
    ++rx_count;
    const uint8_t b = static_cast<uint8_t>(raw);
    // Binary frames start with 0xAA 0x55; a stray 0xAA must not permanently latch binary mode.
    if (bin_decoder.inFrame() || b == sl_proto::kHeader0) {
      const bool lone_header = (bin_decoder.bufferedBytes() == 1);
      sl_proto::Frame frame;
      if (bin_decoder.feedByte(b, &frame)) {
        handleBinaryFrame(frame);
        continue;
      }
      if (bin_decoder.inFrame() || b == sl_proto::kHeader0) {
        continue;
      }
      // Only a lone stray 0xAA followed by a non-0x55 byte falls back to ASCII; corrupted
      // binary payload bytes are dropped instead of being interpreted as CLI commands.
      if (!lone_header || (b < 0x20 && b != '\r' && b != '\n')) {
        continue;
      }
    }
    const char c = static_cast<char>(raw);
    if (c == '\0') {
      rx_overflow = true;
      continue;
    }
    if (c == '\r' || c == '\n') {
      if (rx_overflow) {
        rx_overflow = false;
        rx_len = 0;
        Serial.println(F("#ERR line too long"));
        return;
      } else if (rx_len > 0) {
        rx_buf[rx_len] = '\0';
        handleLine(rx_buf);
        rx_len = 0;
        return;
      }
    } else if (!rx_overflow) {
      if (rx_len + 1 < sizeof(rx_buf)) {
        rx_buf[rx_len++] = c;
      } else {
        rx_overflow = true;
      }
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(sl_cfg::kSerialBaud);
  guard.begin();
  board0.begin();
#if FOC_DUAL_CHANNEL
  board1.begin();
  // Initialize both PWM drivers LOW before either channel raises shared GPIO12 ENABLE for CS align.
  drive0.beginDriver(false);
  drive1.beginDriver(false);
  drive0.alignIfPowered();
  drive1.alignIfPowered();
  board0.startBackgroundTask(sl_cfg::kOuterLoopPeriodMs);
  board1.startBackgroundTask(sl_cfg::kOuterLoopPeriodMs);
#else
  drive0.begin(true);
  board0.startBackgroundTask(sl_cfg::kOuterLoopPeriodMs);
#endif
  printHelp();
}

void loop() {
  auto serviceGuardTrip = [&]() {
    if (!guard.tripped()) return false;
    guard.clearTrip();
    guard.disarm();
    clearAllBridgeCmdActive();
    emergencyStopAll("WATCHDOG_TRIP", sl_proto::kFaultWatchdog);
    return true;
  };

  serviceGuardTrip();
  pollSerial();
  serviceGuardTrip();

  const uint32_t now_ms = millis();
#if FOC_DUAL_CHANNEL
  {
    const bool timeout0 =
        bridge_cmd_active[0] &&
        static_cast<uint32_t>(now_ms - last_bridge_cmd_ms[0]) >= sl_cfg::kCmdTimeoutMs;
    const bool timeout1 =
        bridge_cmd_active[1] &&
        static_cast<uint32_t>(now_ms - last_bridge_cmd_ms[1]) >= sl_cfg::kCmdTimeoutMs;
    if (timeout0 || timeout1) {
      // Either channel timing out stops both channels (one wheel must never drive alone).
      clearAllBridgeCmdActive();
      stopAllDrives();
      Serial.print(F("#CMD_TIMEOUT both ch="));
      Serial.print(timeout0 ? 0 : 1);
      Serial.print(',');
      Serial.println(timeout1 ? 1 : 0);
    }
  }

  // Same-axle cooperative slowdown: if one wheel falls back to I/f or triggers RESYNC,
  // scale the peer wheel down to preserve straight tracking and share climbing load.
  drive0.setPeerSpeedScale(drive1.needsPeerSlowdown() ? sl_cfg::kDualPeerFallbackScale : 1.0f);
  drive1.setPeerSpeedScale(drive0.needsPeerSlowdown() ? sl_cfg::kDualPeerFallbackScale : 1.0f);

  drive0.poll(drive1.enabled());
  // M0 and M1 share GPIO12 ENABLE: if M0 faults, cut shared ENABLE and stop M1 before M1 runs another cycle.
  if (drive0.faulted()) {
    if (!drive1.faulted()) {
      drive1.emergencyStop("PEER_FAULT_M0", sl_proto::kFaultExternal);
    }
    digitalWrite(sl_cfg::kSharedEnablePin, LOW);
  } else {
    drive1.poll(drive0.enabled());
    if (drive1.faulted() && !drive0.faulted()) {
      drive0.emergencyStop("PEER_FAULT_M1", sl_proto::kFaultExternal);
    }
  }
  // Combined board current: M0 + M1 phase peaks share the INA240/board thermal budget.
  {
    const float total_i = drive0.phaseCurrentPeak() + drive1.phaseCurrentPeak();
    const bool over = !std::isfinite(total_i) || total_i >= sl_cfg::kTotalBoardOcTripA;
    if (total_oc_db.update(now_ms, over, sl_cfg::kTotalBoardOcTripMs)) {
      clearAllBridgeCmdActive();
      emergencyStopAll("OC_TOTAL", sl_proto::kFaultOverCurrent);
      Serial.print(F("#FAULT OC_TOTAL I_tot="));
      Serial.print(total_i, 2);
      Serial.println(F(" A"));
    }
  }
  serviceGuardTrip();
  const bool any_enabled = (drive0.enabled() || drive1.enabled()) && !guard.tripped();
  digitalWrite(sl_cfg::kSharedEnablePin, any_enabled ? HIGH : LOW);
#else
  if (bridge_cmd_active[0] &&
      static_cast<uint32_t>(now_ms - last_bridge_cmd_ms[0]) >= sl_cfg::kCmdTimeoutMs) {
    bridge_cmd_active[0] = false;
    stopAllDrives();
    Serial.println(F("#CMD_TIMEOUT"));
  }

  drive0.poll(false);
  serviceGuardTrip();
  const bool any_enabled = drive0.enabled() && !guard.tripped();
#endif

  if (any_enabled && !guard.tripped()) {
    guard.arm();
    guard.feed();
  } else {
    guard.disarm();
  }

  if (binary_telem) {
    if (static_cast<uint32_t>(now_ms - last_bin_telem_ms) >= 10u) {
      last_bin_telem_ms = now_ms;
      sl_proto::DualStateFeedback fb;
      drive0.fillBinaryTelemetry(&fb, 0);
#if FOC_DUAL_CHANNEL
      drive1.fillBinaryTelemetry(&fb, 1);
      fb.thermal_pct = std::max(fb.thermal_pct, drive1.thermalPercent());
      if (fb.fault_code == sl_proto::kFaultNone && drive1.faulted()) {
        fb.fault_code = drive1.faultCode();
      }
#endif
      fb.rx_crc_err = static_cast<uint8_t>(bin_decoder.errorCount() > 255 ? 255
                                                                           : bin_decoder.errorCount());
      uint8_t out[sl_proto::kMaxFrameSize];
      const size_t n = sl_proto::EncodeDualState(out, sizeof(out), bin_tx_seq++, fb);
      if (n > 0 && Serial.availableForWrite() >= static_cast<int>(n)) {
        Serial.write(out, n);
        drive0.clearResyncTelemetryPending();
#if FOC_DUAL_CHANNEL
        drive1.clearResyncTelemetryPending();
#endif
      }
    }
    if (static_cast<uint32_t>(now_ms - last_debug_telem_ms) >= kDebugTelemetryPeriodMs) {
      last_debug_telem_ms = now_ms;
      sl_proto::DebugStateFeedback debug_fb;
      drive0.fillDebugTelemetry(&debug_fb, 0);
#if FOC_DUAL_CHANNEL
      drive1.fillDebugTelemetry(&debug_fb, 1);
      if (debug_fb.fault_code == sl_proto::kFaultNone && drive1.faulted()) {
        debug_fb.fault_code = drive1.faultCode();
      }
#endif
      debug_fb.uptime_ms = millis();
      const uint32_t crc_err = bin_decoder.errorCount();
      debug_fb.rx_crc_err = static_cast<uint16_t>(crc_err > 65535u ? 65535u : crc_err);
      debug_fb.tx_drop = debug_tx_drop;
      debug_fb.guard_tripped = guard.tripped() ? 1 : 0;
      uint8_t debug_out[sl_proto::kMaxFrameSize];
      const size_t dn =
          sl_proto::EncodeDebugState(debug_out, sizeof(debug_out), bin_tx_seq++, debug_fb);
      if (dn > 0 && Serial.availableForWrite() >= static_cast<int>(dn)) {
        Serial.write(debug_out, dn);
      } else if (debug_tx_drop < 65535) {
        ++debug_tx_drop;
      }
    }
    for (int ch = 0; ch < kNumChannels; ++ch) {
      const bool f = (ch == 0) ? drive0.faulted() : (
#if FOC_DUAL_CHANNEL
          drive1.faulted()
#else
          false
#endif
      );
      if (f && !fault_reported[ch]) {
        fault_reported[ch] = true;
        const uint8_t code = (ch == 0) ? drive0.faultCode() : (
#if FOC_DUAL_CHANNEL
            drive1.faultCode()
#else
            static_cast<uint8_t>(0)
#endif
        );
#if FOC_DUAL_CHANNEL
        SlDrive& drive = (ch == 0) ? drive0 : drive1;
#else
        SlDrive& drive = drive0;
#endif
        sendFaultEvent(ch, code, drive.phaseCurrentPeak(), drive.inputVoltage());
        sendFaultEvent(ch, code, drive.phaseCurrentPeak(), drive.inputVoltage());
        sendFaultEvent(ch, code, drive.phaseCurrentPeak(), drive.inputVoltage());
      } else if (!f) {
        fault_reported[ch] = false;
      }
    }
  } else {
#if FOC_DUAL_CHANNEL
    drive0.printBridgeTelemetryIfDue(now_ms);
    drive1.printBridgeTelemetryIfDue(now_ms);
#else
    drive0.printTelemetryIfDue(now_ms);
#endif
  }
}
