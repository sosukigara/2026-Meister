#ifndef SL_CONTROL_MATH_H
#define SL_CONTROL_MATH_H

namespace sl_ctrl {

struct DqFeedForward {
  float vd_v = 0.0f;
  float vq_v = 0.0f;
};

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

// Estimates pre-emptive I/f current from mechanical active power + AS5600 wheel-speed lag.
float computeAdaptiveIfCurrent(float cmd_motor_rad_s, float wheel_meas_rad_s, bool outer_loop_enabled,
                               bool as5600_ok, float active_power_w, float flux_linkage_wb,
                               int pole_pairs, float idle_a, float max_a);

// Smooth cosine-based current attenuation factor during I/f -> closed-loop transition.
float computeCosineSwitchingScale(float phase_err_rad);

// Regenerative overvoltage (OVP) braking current scale: 1.0 below 13.0 V, tapers to 0.0 at 13.8 V.
float computeOvpRegenScale(float vin_v);

struct IpdResult {
  float elec_angle_rad = 0.0f;  // Estimated initial rotor electrical d-axis angle [0, 2pi)
  float confidence = 0.0f;      // Normalized 2nd-harmonic saliency contrast (0..1)
  bool valid = false;
};

// Estimates initial rotor electrical angle [0, 2pi) from 6 space-vector pulse current peaks
// spaced every 60 deg (0, 60, 120, 180, 240, 300 deg) using 2nd-harmonic saliency + 1st-harmonic polarity.
IpdResult computeIpdElectricalAngle(const float peak_currents_6[6]);

}  // namespace sl_ctrl

#endif  // SL_CONTROL_MATH_H
