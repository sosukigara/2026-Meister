#ifndef SL_SAFETY_MATH_H
#define SL_SAFETY_MATH_H

#include <cmath>
#include <cstdint>

namespace sl_ctrl {

// Software I^2t copper-loss thermal guard (Arduino-independent, 100 Hz nominal).
// E_{k+1} = max(0, E_k + (I_rms^2 - I_cont^2)*dt - E_k/tau_cool*dt)
struct ThermalI2tConfig {
  float i_cont_a = 1.30f;
  float tau_cool_s = 60.0f;
  float e_warn_a2s = 45.0f;
  float e_trip_a2s = 80.0f;
};

struct ThermalUpdate {
  float energy_a2s = 0.0f;
  float current_scale = 1.0f;  // 1.0 -> full limit, linearly derates to 0 at trip
  bool warn = false;
  bool trip = false;
};

class ThermalI2tGuard {
 public:
  explicit ThermalI2tGuard(const ThermalI2tConfig& cfg = {}) : cfg_(cfg) {}

  void reset() {
    energy_ = 0.0f;
    tripped_ = false;
  }

  // Explicit fault clear (S command): release the latch while keeping the modelled energy.
  void clearTrip() { tripped_ = false; }

  const ThermalI2tConfig& config() const { return cfg_; }
  float energy() const { return energy_; }
  bool tripped() const { return tripped_; }

  ThermalUpdate update(float phase_current_rms_a, float dt_s) {
    ThermalUpdate out;
    if (!std::isfinite(phase_current_rms_a) || phase_current_rms_a < 0.0f) {
      phase_current_rms_a = 0.0f;
    }
    if (!std::isfinite(dt_s) || dt_s <= 0.0f) {
      return snapshot();
    }
    if (dt_s > 1.0f) {
      dt_s = 1.0f;
    }
    const float tau = cfg_.tau_cool_s > 0.01f ? cfg_.tau_cool_s : 0.01f;
    const float i_cont = cfg_.i_cont_a > 0.0f ? cfg_.i_cont_a : 1.30f;
    const float heating = (phase_current_rms_a * phase_current_rms_a - i_cont * i_cont) * dt_s;
    const float cooling = (energy_ / tau) * dt_s;
    energy_ += heating - cooling;
    if (energy_ < 0.0f) {
      energy_ = 0.0f;
    }
    if (!tripped_ && energy_ >= cfg_.e_trip_a2s) {
      tripped_ = true;
    }
    if (tripped_) {
      // Cool down while disabled; release the latch once energy falls to the warn threshold.
      if (energy_ <= cfg_.e_warn_a2s) {
        tripped_ = false;
      } else {
        out.energy_a2s = energy_;
        out.current_scale = 0.0f;
        out.warn = true;
        out.trip = true;
        return out;
      }
    }
    out.energy_a2s = energy_;
    if (energy_ >= cfg_.e_warn_a2s) {
      const float span = cfg_.e_trip_a2s - cfg_.e_warn_a2s;
      const float frac = (span > 0.0f) ? (energy_ - cfg_.e_warn_a2s) / span : 1.0f;
      out.current_scale = 1.0f - frac < 0.0f ? 0.0f : 1.0f - frac;
      out.warn = true;
    }
    return out;
  }

 private:
  ThermalUpdate snapshot() const {
    ThermalUpdate out;
    out.energy_a2s = energy_;
    out.trip = tripped_;
    out.warn = tripped_ || energy_ >= cfg_.e_warn_a2s;
    if (tripped_) {
      out.current_scale = 0.0f;
    } else if (energy_ >= cfg_.e_warn_a2s) {
      const float span = cfg_.e_trip_a2s - cfg_.e_warn_a2s;
      const float frac = (span > 0.0f) ? (energy_ - cfg_.e_warn_a2s) / span : 1.0f;
      out.current_scale = 1.0f - frac < 0.0f ? 0.0f : 1.0f - frac;
    }
    return out;
  }

  ThermalI2tConfig cfg_;
  float energy_ = 0.0f;
  bool tripped_ = false;
};

}  // namespace sl_ctrl

#endif  // SL_SAFETY_MATH_H
