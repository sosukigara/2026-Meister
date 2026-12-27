#ifndef SL_CONTROL_MATH_H
#define SL_CONTROL_MATH_H

#include <cstdint>

#include "sl_power_profile.h"

namespace sl_ctrl {

struct DqFeedForward {
  float vd_v = 0.0f;
  float vq_v = 0.0f;
};

// Shared dt clamp so the alpha-beta filter and its residual-gate prediction always agree.
float clampAlphaBetaDt(float dt_s);

// Second-order alpha-beta tracking filter for 1/20 wheel-axis AS5600 (100 Hz).
// Suppresses 12-bit quantization noise with lower phase lag than 1-tick finite difference + 1st-order LPF.
class AlphaBetaFilter {
 public:
  AlphaBetaFilter(float alpha, float beta);

  void reset(float pos_rad = 0.0f, float vel_rad_s = 0.0f);
  void update(float meas_pos_rad, float dt_s);

  float positionRad() const { return pos_rad_; }
  float velocityRadS() const { return vel_rad_s_; }

 private:
  float alpha_;
  float beta_;
  bool initialized_ = false;
  float pos_rad_ = 0.0f;
  float vel_rad_s_ = 0.0f;
};

// Active-power oscillation damper for I/f synchronous drive (MathWorks I-F active damping).
// Feeds back only the AC fluctuation dP = P - P_lpf so steady-state load introduces zero speed error.
class ActivePowerDamper {
 public:
  ActivePowerDamper(float gain_rad_s_per_w, float lpf_hz, float max_delta_rad_s);

  void reset();
  // Returns motor mechanical speed delta [rad/s] to add to I/f target (negative when power surges).
  float update(float vq_v, float vd_v, float iq_a, float id_a, float r_eff_ohms, float dt_s);

  float activePowerW() const { return last_power_w_; }
  float powerDeltaW() const { return last_delta_w_; }

 private:
  float gain_rad_s_per_w_;
  float lpf_hz_;
  float max_delta_rad_s_;
  bool initialized_ = false;
  float power_lpf_w_ = 0.0f;
  float last_power_w_ = 0.0f;
  float last_delta_w_ = 0.0f;
};

// Computes BEMF + d-q cross-coupling feedforward voltages for both open-loop I/f and closed-loop FOC.
DqFeedForward computeDecouplingFeedForward(float motor_rad_s, int pole_pairs, float kv_rating,
                                           float ld_h, float lq_h, float id_a, float iq_a,
                                           float voltage_limit_v);

// Computes BEMF-only q-axis feedforward (use when SimpleFOC 2.4.0 internal d-q decoupling is active).
float computeBemfFeedForwardVolts(float motor_rad_s, float kv_rating, float voltage_limit_v);

// Computes inverter-output 3-phase dead-time compensation projected onto rotating d-q coordinates.
DqFeedForward computeDeadTimeDqComp(float id_a, float iq_a, float elec_angle_rad,
                                    float v_deadtime_v, float i_thresh_a);

// Computes MTPA d-axis current setpoint (<= 0) for salient IPMSM (Ld < Lq) within current circle.
float computeMtpaId(float iq_a, float psi_m_wb, float ld_h, float lq_h, float max_neg_id_a,
                    float current_limit_a);

// Computes low-speed I/f slip-prevention frequency scale (0.55..1.0) when AS5600 lags heavily.
float computeIfSlipSlowbackScale(float cmd_motor_rad_s, float wheel_meas_rad_s,
                                 bool outer_loop_enabled, bool as5600_ok);

struct FluxDeadTimeIdResult {
  float flux_linkage_wb = 0.0f;
  float kv_rating = 0.0f;
  float v_deadtime_v = 0.0f;
  bool valid = false;
};

// Two-point no-load identification using AS5600-measured mechanical speeds and separated d/q voltages:
// In forced +q I/f at no load, BEMF lies along -d (v_bemf ~ w_e * psi_m) while dead-time drop lies
// along +q (v_dt_nom ~ v_dt + viscous_friction * w_e). Separating the orthogonal axes avoids
// hypot() crushing the dead-time intercept.
FluxDeadTimeIdResult computeFluxAndDeadTimeFromTwoPoint(float w1_mech_rad_s, float v1_bemf_v,
                                                        float v1_dt_nom_v, float w2_mech_rad_s,
                                                        float v2_bemf_v, float v2_dt_nom_v,
                                                        int pole_pairs);

// Unified closed-loop velocity controller replacing the 3-loop cascade:
// P-term uses backlash-free observer velocity, I-term uses drift-free 1/20 AS5600 velocity,
// with back-calculation anti-windup and iq* slew-rate limiting.
class DualFeedbackSpeedController {
 public:
  DualFeedbackSpeedController(float kp, float ki, float kb, float iq_slew_a_per_s);

  void reset(float initial_iq_a = 0.0f);
  float update(float cmd_motor_rad_s, float obs_motor_rad_s, float wheel_meas_rad_s,
               bool use_as5600_i, float iq_limit_a, float dt_s);

  float integrator() const { return integrator_; }
  float lastOutput() const { return last_iq_; }

 private:
  float kp_;
  float ki_;
  float kb_;
  float iq_slew_a_per_s_;
  float integrator_ = 0.0f;
  float last_iq_ = 0.0f;
};

// Estimates pre-emptive I/f current from mechanical active power + AS5600 wheel-speed lag.
float computeAdaptiveIfCurrent(float cmd_motor_rad_s, float wheel_meas_rad_s, bool outer_loop_enabled,
                               bool as5600_ok, float active_power_w, float flux_linkage_wb,
                               int pole_pairs, float idle_a, float max_a);

// Smooth cosine-based current attenuation factor during I/f -> closed-loop transition.
float computeCosineSwitchingScale(float phase_err_rad);

// Regenerative overvoltage (OVP) braking current scale: 1.0 below 13.0 V, tapers to 0.0 at 13.8 V.
float computeOvpRegenScale(float vin_v,
                           const sl_cfg::PowerProfile& profile = sl_cfg::kProfileBench12V6A);

struct IpdResult {
  float elec_angle_rad = 0.0f;  // Estimated initial rotor electrical d-axis angle [0, 2pi)
  float confidence = 0.0f;      // Normalized 2nd-harmonic saliency contrast (0..1)
  bool valid = false;
};

// Estimates initial rotor electrical angle [0, 2pi) from 6 space-vector pulse current peaks
// spaced every 60 deg (0, 60, 120, 180, 240, 300 deg) using 2nd-harmonic saliency + 1st-harmonic polarity.
IpdResult computeIpdElectricalAngle(const float peak_currents_6[6]);

// Returns peak 3-phase current magnitude max(|ia|, |ib|, |ia + ib|), or INFINITY on non-finite input
// so overcurrent guards always fail safe instead of dropping NaN in comparisons.
float computePeakPhaseCurrent(float ia, float ib);

// Leaky integrator debounce: prevents 6th-harmonic ripple dips from resetting OC timers.
// Handles uint32_t rollover safely and rejects backwards timestamp jumps.
struct LeakyDebounce {
  uint32_t accum_ms = 0;
  uint32_t last_ms = 0;
  bool initialized = false;

  void reset() {
    accum_ms = 0;
    initialized = false;
  }

  bool update(uint32_t now_ms, bool active, uint32_t trip_ms) {
    if (!initialized) {
      last_ms = now_ms;
      initialized = true;
      if (trip_ms == 0u && active) return true;
      return false;
    }
    const uint32_t dt = static_cast<uint32_t>(now_ms - last_ms);
    last_ms = now_ms;
    const uint32_t step = (dt > 0x80000000u) ? 0u : (dt > 100u ? 100u : dt);
    if (active) {
      if (trip_ms == 0u) return true;
      if (accum_ms >= trip_ms || step >= (trip_ms - accum_ms)) {
        accum_ms = trip_ms;
      } else {
        accum_ms += step;
      }
      return accum_ms >= trip_ms;
    }
    accum_ms = (accum_ms > step) ? (accum_ms - step) : 0u;
    return false;
  }
};

}  // namespace sl_ctrl

#endif  // SL_CONTROL_MATH_H
