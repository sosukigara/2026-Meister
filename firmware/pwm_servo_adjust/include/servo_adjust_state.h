#pragma once

#include <stdint.h>

namespace servo_adjust {

// Pure adjustment state: pulse target, limits, presets, jog and sweep.
class ServoAdjustState {
 public:
  ServoAdjustState(uint16_t min_us, uint16_t max_us, uint16_t neutral_us, uint16_t step_us,
                   uint16_t sweep_half_ms);

  uint16_t pulseUs() const { return pulse_us_; }
  uint16_t minUs() const { return min_us_; }
  uint16_t maxUs() const { return max_us_; }
  uint16_t neutralUs() const { return neutral_us_; }
  uint16_t stepUs() const { return step_us_; }
  bool sweeping() const { return sweeping_; }

  // Preset cycle while idle: neutral -> min -> max -> neutral.
  // While sweeping, stops the sweep and returns to neutral.
  uint16_t OnShortPress();
  uint16_t OnLongPress(uint32_t now_ms);
  bool UpdateSweep(uint32_t now_ms);
  bool ToggleSweep(uint32_t now_ms);

  void SetPulseUs(int32_t pulse_us);
  void SetAngleTenths(int32_t angle_tenths);
  void JogSteps(int32_t steps);
  void GoNeutral();

  bool SetMinUs(int32_t us);
  bool SetMaxUs(int32_t us);
  bool SetNeutralUs(int32_t us);
  bool SetStepUs(int32_t us);

 private:
  enum class Preset : uint8_t { kNeutral = 0, kMin = 1, kMax = 2 };

  uint16_t PresetPulse() const;
  void StopSweep();

  uint16_t min_us_;
  uint16_t max_us_;
  uint16_t neutral_us_;
  uint16_t step_us_;
  uint32_t sweep_half_ms_;
  uint16_t pulse_us_ = 0;

  Preset preset_ = Preset::kNeutral;
  bool sweeping_ = false;
  int8_t sweep_dir_ = 1;
  uint32_t sweep_last_ms_ = 0;
  uint32_t sweep_remainder_ = 0;
};

}  // namespace servo_adjust
