#ifdef ARDUINO

#include "adjust_app.h"

#include <Arduino.h>

#include "servo_adjust_config.h"
#include "servo_adjust_math.h"

namespace servo_adjust {

AdjustApp::AdjustApp()
    : state_(config::kMinPulseUs, config::kMaxPulseUs, config::kNeutralPulseUs, config::kStepUs,
             config::kSweepHalfPeriodMs),
      servo_(),
      button_(config::kPushPin, config::kButtonDebounceMs, config::kButtonLongPressMs),
      console_() {}

void AdjustApp::Begin() {
  Serial.begin(config::kConsoleBaud);
  button_.Begin();
  const bool pwm_ok = servo_.Begin(config::kServoPin, config::kPwmFreqHz,
                                   config::kPwmResolutionBits);

  Serial.println();
  Serial.println(F("# PWM_SERVO adjustment firmware"));
  Serial.printf("# push=GPIO%d active=LOW(internal pull-up) servo=GPIO%d %luHz %ubit\n",
                static_cast<int>(config::kPushPin), static_cast<int>(config::kServoPin),
                static_cast<unsigned long>(config::kPwmFreqHz),
                static_cast<unsigned>(config::kPwmResolutionBits));
  if (!pwm_ok) {
    Serial.println(F("#ERR LEDC attach failed; PWM output inactive"));
  }

  state_.GoNeutral();
  SyncOutput(millis(), true);
  PrintHelp();
}

void AdjustApp::Poll() {
  const uint32_t now = millis();

  state_.UpdateSweep(now);

  const ButtonEvent event = button_.Poll(now);
  if (event == ButtonEvent::kShortPress) {
    state_.OnShortPress();
  } else if (event == ButtonEvent::kLongPress) {
    state_.OnLongPress(now);
  }
  bool force_report = (event != ButtonEvent::kNone);

  char line[config::kConsoleLineCap];
  const ConsoleResult result = console_.Poll(line, sizeof(line));
  if (result == ConsoleResult::kOverflow) {
    Serial.println(F("#ERR line too long"));
  } else if (result == ConsoleResult::kLine) {
    if (line[0] != '\0') {
      HandleCommand(ParseCommand(line));
      force_report = true;
    }
  }

  SyncOutput(now, force_report);
}

void AdjustApp::HandleCommand(const Command& cmd) {
  switch (cmd.type) {
    case CommandType::kNone:
      return;
    case CommandType::kInvalid:
      Serial.println(F("#ERR invalid command (send ?)"));
      return;
    case CommandType::kHelp:
      PrintHelp();
      return;
    case CommandType::kInfo:
      PrintStatus();
      return;
    case CommandType::kNeutral:
      state_.GoNeutral();
      return;
    case CommandType::kJogUp:
      state_.JogSteps(cmd.value);
      return;
    case CommandType::kJogDown:
      state_.JogSteps(-cmd.value);
      return;
    case CommandType::kSetPulse:
      state_.SetPulseUs(cmd.value);
      return;
    case CommandType::kSetAngle:
      state_.SetAngleTenths(cmd.value);
      return;
    case CommandType::kToggleSweep:
      state_.ToggleSweep(millis());
      return;
    case CommandType::kOutputOff:
      output_enabled_ = false;
      return;
    case CommandType::kOutputOn:
      output_enabled_ = true;
      return;
    case CommandType::kSetMin:
      if (state_.SetMinUs(cmd.value)) {
        Serial.printf("#LIMITS min=%uus max=%uus neutral=%uus\n",
                      static_cast<unsigned>(state_.minUs()),
                      static_cast<unsigned>(state_.maxUs()),
                      static_cast<unsigned>(state_.neutralUs()));
      } else {
        Serial.println(F("#ERR mn must be 500..2500us and < mx"));
      }
      return;
    case CommandType::kSetMax:
      if (state_.SetMaxUs(cmd.value)) {
        Serial.printf("#LIMITS min=%uus max=%uus neutral=%uus\n",
                      static_cast<unsigned>(state_.minUs()),
                      static_cast<unsigned>(state_.maxUs()),
                      static_cast<unsigned>(state_.neutralUs()));
      } else {
        Serial.println(F("#ERR mx must be 500..2500us and > mn"));
      }
      return;
    case CommandType::kSetNeutral:
      if (state_.SetNeutralUs(cmd.value)) {
        Serial.printf("#NEUTRAL %uus\n", static_cast<unsigned>(state_.neutralUs()));
      } else {
        Serial.println(F("#ERR nt must be within mn..mx"));
      }
      return;
    case CommandType::kSetStep:
      if (state_.SetStepUs(cmd.value)) {
        Serial.printf("#STEP %uus\n", static_cast<unsigned>(state_.stepUs()));
      } else {
        Serial.println(F("#ERR st must be 5..500us"));
      }
      return;
  }
}

void AdjustApp::SyncOutput(uint32_t now_ms, bool force_report) {
  const uint16_t pulse = state_.pulseUs();
  if (output_enabled_) {
    if (off_written_ || pulse != written_pulse_) {
      servo_.WritePulseUs(pulse);
      written_pulse_ = pulse;
      off_written_ = false;
    }
  } else if (!off_written_) {
    servo_.Off();
    off_written_ = true;
  }

  const bool differs = !reported_any_ || pulse != reported_pulse_ ||
                       output_enabled_ != reported_enabled_ ||
                       state_.sweeping() != reported_sweeping_;
  if (!differs) {
    return;
  }
  if (state_.sweeping() && !force_report && reported_any_ &&
      static_cast<uint32_t>(now_ms - last_report_ms_) < config::kTelemetryIntervalMs) {
    return;
  }

  PrintStatus();
  reported_any_ = true;
  reported_pulse_ = pulse;
  reported_enabled_ = output_enabled_;
  reported_sweeping_ = state_.sweeping();
  last_report_ms_ = now_ms;
}

void AdjustApp::PrintStatus() const {
  const uint16_t pulse = state_.pulseUs();
  const int32_t angle = EstimateAngleTenths(pulse, state_.minUs(), state_.maxUs());
  Serial.printf(
      "#PWM pulse=%uus angle=%d.%ddeg min=%uus max=%uus neutral=%uus step=%uus sweep=%s out=%s\n",
      static_cast<unsigned>(pulse), static_cast<int>(angle / 10),
      static_cast<int>(angle % 10), static_cast<unsigned>(state_.minUs()),
      static_cast<unsigned>(state_.maxUs()), static_cast<unsigned>(state_.neutralUs()),
      static_cast<unsigned>(state_.stepUs()), state_.sweeping() ? "on" : "off",
      output_enabled_ ? "on" : "off");
}

void AdjustApp::PrintHelp() const {
  Serial.println(F("# Commands (115200, one per line):"));
  Serial.println(F("#   a <deg>   set angle 0..180 (e.g. a 90, a 45.5)"));
  Serial.println(F("#   <us>      set pulse width in us (clamped to mn..mx)"));
  Serial.println(F("#   + [n]     jog +n steps (default 1; step default 50us)"));
  Serial.println(F("#   - [n]     jog -n steps"));
  Serial.println(F("#   c         neutral / center"));
  Serial.println(F("#   s         toggle mn<->mx sweep"));
  Serial.println(F("#   mn <us>   set min limit (500..2500)"));
  Serial.println(F("#   mx <us>   set max limit (500..2500)"));
  Serial.println(F("#   nt <us>   set neutral pulse (mn..mx)"));
  Serial.println(F("#   st <us>   set jog step (5..500)"));
  Serial.println(F("#   o | on    PWM output off / on"));
  Serial.println(F("#   i         status, ? = this help"));
  Serial.printf("# Button: short=next preset (neutral->min->max), long(>=%lums)=sweep toggle\n",
                static_cast<unsigned long>(config::kButtonLongPressMs));
}

}  // namespace servo_adjust

#endif  // ARDUINO
