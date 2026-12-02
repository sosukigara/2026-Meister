#include <Arduino.h>

#include <cstdlib>

#include "sl_board.h"
#include "sl_config.h"
#include "sl_drive.h"
#include "sl_guard.h"

namespace {

SlBoard board(sl_cfg::kActivePins.i2c_bus, sl_cfg::kActivePins.i2c_sda, sl_cfg::kActivePins.i2c_scl);
SlDrive drive(board);
SlGuard guard(sl_cfg::kSharedEnablePin);

char rx_buf[64];
size_t rx_len = 0;
bool telem_on = true;

void printHelp() {
  Serial.println(F("#HELP 1ch Hybrid Sensorless FOC + 1/20 Wheel AS5600 (12V 6A guarded)"));
  Serial.println(F("#  1            : Step 1 - Current-sense zero-offset & 3-phase split probe"));
  Serial.println(F("#  2 [V]        : Step 2 - characteriseMotor(V) R/Lq + auto tuneCurrentController (0.22V, max 0.30V)"));
  Serial.println(F("#  3 <m_rps>    : Step 3 - No-load motor spin test (outer AS5600 loop OFF)"));
  Serial.println(F("#  4 <w_rps>    : Step 4 - Wheel velocity control (outer AS5600 PI + odom + 12V6A guard ON)"));
  Serial.println(F("#  S            : STOP & clear latched fault"));
  Serial.println(F("#  A [Hz]       : Auto-tune current PI from measured loopFOC() Hz (or explicit Hz)"));
  Serial.println(F("#  B <A>        : Set per-motor DC bus current cap (0.5-3.0 A; 0.85 for 6WD 12V 6A, 2.5 bench)"));
  Serial.println(F("#  P <pp>       : Set pole pairs (20 or 21)"));
  Serial.println(F("#  R <ohm>      : Set phase resistance [ohm]"));
  Serial.println(F("#  H <mH>       : Set phase inductance [mH]"));
  Serial.println(F("#  K <kv>       : Set KV rating [rpm/V]"));
  Serial.println(F("#  L <A>        : Set phase current limit (0.5-2.5 A)"));
  Serial.println(F("#  V <V>        : Set voltage limit (1.0-8.0 V, default 5.5 V)"));
  Serial.println(F("#  U <A>        : Set max low-speed I/f current (0.5-2.2 A, idles at 0.9 A)"));
  Serial.println(F("#  E            : Read independent wheel AS5600 status & angle"));
  Serial.println(F("#  Z            : Reset wheel AS5600 odometry to 0 rad"));
  Serial.println(F("#  F            : Flip wheel AS5600 sign (use if 1/20 gear stage reverses direction)"));
  Serial.println(F("#  T            : Toggle continuous 20 Hz AS5600 odometry/FOC CSV stream"));
  Serial.println(F("#  ?            : Print help & parameters"));
  Serial.println(F("#CSV t_s,state,cmd_m_rps,obs_m_rps,wheel_rad,wheel_rps,iq,id,vq,ipeak,trim,phase_deg,ibus_a,ilim_a"));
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
  const bool valid_num = has_arg && (endptr != arg);
  if (has_arg && !valid_num) {
    Serial.print(F("#ERR invalid number: "));
    Serial.println(arg);
    return;
  }

  switch (cmd) {
    case 'S':
      drive.stop();
      drive.clearFault();
      guard.disarm();
      guard.clearTrip();
      Serial.println(F("#STOPPED"));
      break;
    case '1':
    case 'I':
      guard.disarm();
      drive.runStep1CurrentSenseCheck();
      break;
    case '2':
      guard.disarm();
      drive.runStep2CharacteriseMotor(has_arg ? val : sl_cfg::kCharVoltageDefaultV);
      break;
    case '3':
      if (!has_arg) {
        Serial.println(F("#ERR usage: 3 <motor_rps>"));
      } else {
        drive.runStep3NoLoadMotorRps(val);
      }
      break;
    case '4':
      if (!has_arg) {
        Serial.println(F("#ERR usage: 4 <wheel_rps>"));
      } else {
        drive.runStep4WheelRps(val);
      }
      break;
    case 'A':
      drive.autoTuneCurrentController(has_arg ? val : 0.0f);
      break;
    case 'B':
      if (has_arg) drive.setMaxBusCurrent(val);
      break;
    case 'P':
      if (has_arg) drive.setPolePairs(static_cast<int>(val));
      break;
    case 'R':
      if (has_arg) drive.setResistance(val);
      break;
    case 'H':
      if (has_arg) drive.setInductanceMilliHenry(val);
      break;
    case 'K':
      if (has_arg) drive.setKvRating(val);
      break;
    case 'L':
      if (has_arg) drive.setCurrentLimit(val);
      break;
    case 'V':
      if (has_arg) drive.setVoltageLimit(val);
      break;
    case 'U':
      if (has_arg) drive.setOpenLoopCurrent(val);
      break;
    case 'E':
      board.updateWheelEncoder(millis());
      drive.printEncoderStatus();
      break;
    case 'Z':
      drive.resetOdometry();
      break;
    case 'F':
      board.setInvertWheelEncoder(!board.invertWheelEncoder());
      Serial.print(F("#AS5600_INVERT "));
      Serial.println(board.invertWheelEncoder() ? 1 : 0);
      break;
    case 'T':
      telem_on = !telem_on;
      drive.setTelemetryEnabled(telem_on);
      break;
    case '?':
      drive.printStatus();
      printHelp();
      break;
    default:
      Serial.print(F("#ERR unknown cmd: "));
      Serial.println(cmd);
      break;
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (rx_len > 0) {
        rx_buf[rx_len] = '\0';
        handleLine(rx_buf);
        rx_len = 0;
      }
    } else if (rx_len + 1 < sizeof(rx_buf)) {
      rx_buf[rx_len++] = c;
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(sl_cfg::kSerialBaud);
  guard.begin();
  board.begin();
  drive.begin();
  printHelp();
}

void loop() {
  pollSerial();
  if (guard.tripped()) {
    guard.clearTrip();
    guard.disarm();
    drive.emergencyStop("WATCHDOG_TRIP");
  }
  drive.poll();
  if (drive.enabled()) {
    guard.arm();
    guard.feed();
  } else {
    guard.disarm();
  }
  drive.printTelemetryIfDue(millis());
}
