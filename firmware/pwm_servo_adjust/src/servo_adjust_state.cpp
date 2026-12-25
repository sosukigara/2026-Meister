#include "servo_adjust_state.h"

#include "servo_adjust_config.h"
#include "servo_adjust_math.h"

namespace servo_adjust {

ServoAdjustState::ServoAdjustState(uint16_t min_us, uint16_t max_us, uint16_t neutral_us,
                                   uint16_t step_us, uint16_t sweep_half_ms)
    : min_us_(min_us),
      max_us_(max_us > min_us ? max_us : static_cast<uint16_t>(min_us + 1)),
      neutral_us_(neutral_us),
      step_us_(step_us),
      sweep_half_ms_(sweep_half_ms == 0 ? 1 : sweep_half_ms),
      pulse_us_(neutral_us) {
  if (step_us_ < config::kMinStepUs) {
    step_us_ = config::kMinStepUs;
  } else if (step_us_ > config::kMaxStepUs) {
    step_us_ = config::kMaxStepUs;
  }
  if (neutral_us_ < min_us_) {
    neutral_us_ = min_us_;
  } else if (neutral_us_ > max_us_) {
    neutral_us_ = max_us_;
  }
  pulse_us_ = neutral_us_;
}

uint16_t ServoAdjustState::PresetPulse() const {
  switch (preset_) {
    case Preset::kMin:
      return min_us_;
    case Preset::kMax:
      return max_us_;
    case Preset::kNeutral:
    default:
      return neutral_us_;
  }
}

void ServoAdjustState::StopSweep() {
  sweeping_ = false;
  sweep_remainder_ = 0;
}

uint16_t ServoAdjustState::OnShortPress() {
  if (sweeping_) {
    StopSweep();
    pulse_us_ = neutral_us_;
    preset_ = Preset::kNeutral;
    return pulse_us_;
  }
  preset_ = static_cast<Preset>((static_cast<uint8_t>(preset_) + 1) % 3);
  pulse_us_ = PresetPulse();
  return pulse_us_;
}

uint16_t ServoAdjustState::OnLongPress(uint32_t now_ms) {
  ToggleSweep(now_ms);
  return pulse_us_;
}

bool ServoAdjustState::ToggleSweep(uint32_t now_ms) {
  if (sweeping_) {
    StopSweep();
    return false;
  }
  sweeping_ = true;
  sweep_dir_ = (pulse_us_ >= max_us_) ? -1 : 1;
  sweep_last_ms_ = now_ms;
  sweep_remainder_ = 0;
  return true;
}

bool ServoAdjustState::UpdateSweep(uint32_t now_ms) {
  if (!sweeping_) {
    return false;
  }
  const uint32_t elapsed_ms = static_cast<uint32_t>(now_ms - sweep_last_ms_);
  if (elapsed_ms == 0) {
    return false;
  }
  sweep_last_ms_ = now_ms;

  const uint32_t span = static_cast<uint32_t>(max_us_) - min_us_;
  const uint64_t numerator =
      static_cast<uint64_t>(elapsed_ms) * span + static_cast<uint64_t>(sweep_remainder_);
  const uint64_t delta64 = numerator / sweep_half_ms_;
  const uint32_t delta = delta64 > span ? span : static_cast<uint32_t>(delta64);
  if (delta64 > span) {
    sweep_remainder_ = 0;
  } else {
    sweep_remainder_ = static_cast<uint32_t>(numerator % sweep_half_ms_);
  }

  int32_t next = static_cast<int32_t>(pulse_us_) +
                 (sweep_dir_ > 0 ? static_cast<int32_t>(delta) : -static_cast<int32_t>(delta));
  bool hit_limit = false;
  if (next >= static_cast<int32_t>(max_us_)) {
    next = max_us_;
    sweep_dir_ = -1;
    hit_limit = true;
  } else if (next <= static_cast<int32_t>(min_us_)) {
    next = min_us_;
    sweep_dir_ = 1;
    hit_limit = true;
  }
  if (hit_limit) {
    sweep_remainder_ = 0;
  }
  const bool changed = next != static_cast<int32_t>(pulse_us_);
  pulse_us_ = static_cast<uint16_t>(next);
  return changed;
}

void ServoAdjustState::SetPulseUs(int32_t pulse_us) {
  StopSweep();
  pulse_us_ = ClampPulseUs(pulse_us, min_us_, max_us_);
  preset_ = Preset::kNeutral;
}

void ServoAdjustState::SetAngleTenths(int32_t angle_tenths) {
  SetPulseUs(AngleTenthsToPulseUs(angle_tenths, min_us_, max_us_));
}

void ServoAdjustState::JogSteps(int32_t steps) {
  if (steps > 1000) {
    steps = 1000;
  } else if (steps < -1000) {
    steps = -1000;
  }
  SetPulseUs(static_cast<int32_t>(pulse_us_) + steps * static_cast<int32_t>(step_us_));
}

void ServoAdjustState::GoNeutral() { SetPulseUs(neutral_us_); }

bool ServoAdjustState::SetMinUs(int32_t us) {
  if (us < static_cast<int32_t>(config::kHardMinPulseUs) ||
      us > static_cast<int32_t>(config::kHardMaxPulseUs) ||
      us >= static_cast<int32_t>(max_us_)) {
    return false;
  }
  min_us_ = static_cast<uint16_t>(us);
  if (neutral_us_ < min_us_) {
    neutral_us_ = min_us_;
  }
  StopSweep();
  pulse_us_ = ClampPulseUs(pulse_us_, min_us_, max_us_);
  preset_ = Preset::kNeutral;
  return true;
}

bool ServoAdjustState::SetMaxUs(int32_t us) {
  if (us > static_cast<int32_t>(config::kHardMaxPulseUs) ||
      us < static_cast<int32_t>(config::kHardMinPulseUs) ||
      us <= static_cast<int32_t>(min_us_)) {
    return false;
  }
  max_us_ = static_cast<uint16_t>(us);
  if (neutral_us_ > max_us_) {
    neutral_us_ = max_us_;
  }
  StopSweep();
  pulse_us_ = ClampPulseUs(pulse_us_, min_us_, max_us_);
  preset_ = Preset::kNeutral;
  return true;
}

bool ServoAdjustState::SetNeutralUs(int32_t us) {
  if (us < static_cast<int32_t>(min_us_) || us > static_cast<int32_t>(max_us_)) {
    return false;
  }
  neutral_us_ = static_cast<uint16_t>(us);
  return true;
}

bool ServoAdjustState::SetStepUs(int32_t us) {
  if (us < static_cast<int32_t>(config::kMinStepUs) ||
      us > static_cast<int32_t>(config::kMaxStepUs)) {
    return false;
  }
  step_us_ = static_cast<uint16_t>(us);
  return true;
}

}  // namespace servo_adjust
