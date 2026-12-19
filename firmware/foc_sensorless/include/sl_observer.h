#ifndef SL_OBSERVER_H
#define SL_OBSERVER_H

namespace sl_ctrl {

struct ObserverParams {
  int pole_pairs = 20;
  float r_ph_ohms = 0.074f;
  float r_extra_ohms = 0.025f;      // Shunt + MOSFET Rds(on) + wiring
  float ld_h = 0.0000450f;
  float lq_h = 0.0000722f;
  float flux_linkage_wb = 0.00306f; // Derived from KV and pole pairs
  float v_deadtime_v = 0.20f;       // EG2133 dead-time voltage error (observer input only)
  float i_deadtime_thresh_a = 0.15f;
  float ortega_gain_rad_s = 1200.0f;
  float pll_bw_rad_s = 180.0f;
  float pll_damping = 0.85f;
  float pll_enc_guide_gain_rad_s = 12.0f;
  float leso_gain_rad_s = 40.0f;
  float leso_limit_v = 0.35f;
  float max_elec_rad_s = 1600.0f;
};

// Pure C++ Boldea Active-Flux + Ortega nonlinear flux observer with observer-side dead-time
// compensation, bounded d-axis disturbance voltage estimator (LESO), and 2nd-order PLL guided by
// the 1/20 wheel-axis AS5600 speed reference.
class ActiveFluxOrtegaCore {
 public:
  ActiveFluxOrtegaCore();
  explicit ActiveFluxOrtegaCore(const ObserverParams& params);

  void setParams(const ObserverParams& params);
  const ObserverParams& params() const { return p_; }

  void reset(float initial_elec_angle_rad = 0.0f, float initial_elec_omega_rad_s = 0.0f);

  // Advances observer by dt_s using stationary-frame command voltage and measured current.
  // enc_elec_rad_s is wheel_vel_rad_s * gear_ratio * pole_pairs when AS5600 is valid.
  // vin_scale = measured_vin / driver_nominal_vin corrects PWM voltage amplitude during supply sag.
  void step(float u_alpha_v, float u_beta_v, float i_alpha_a, float i_beta_a, float dt_s,
            float enc_elec_rad_s = 0.0f, bool enc_valid = false, float vin_scale = 1.0f);

  float electricalAngleRad() const { return theta_hat_; }
  float rawFluxAngleRad() const { return theta_flux_; }
  float omegaElecRadS() const { return omega_hat_; }
  float omegaMechRadS() const {
    return p_.pole_pairs > 0 ? (omega_hat_ / static_cast<float>(p_.pole_pairs)) : 0.0f;
  }
  float fluxNormWb() const { return flux_norm_; }
  float fluxRatio() const {
    return p_.flux_linkage_wb > 1e-5f ? (flux_norm_ / p_.flux_linkage_wb) : 0.0f;
  }
  float disturbanceDVolts() const { return dist_d_v_; }
  bool fluxValid() const { return flux_valid_; }

  static float fluxLinkageFromKv(float kv_rating, int pole_pairs);

 private:
  ObserverParams p_;
  float x_alpha_ = 0.0f;       // Stator flux estimate alpha [Wb]
  float x_beta_ = 0.0f;        // Stator flux estimate beta [Wb]
  float theta_flux_ = 0.0f;    // Raw active-flux angle [0, 2pi)
  float theta_hat_ = 0.0f;     // PLL-filtered electrical angle [0, 2pi)
  float omega_hat_ = 0.0f;     // PLL-filtered electrical angular velocity [rad/s]
  float flux_norm_ = 0.0f;     // Active-flux vector magnitude [Wb]
  float dist_d_v_ = 0.0f;      // Bounded d-axis disturbance voltage estimate [V]
  bool flux_valid_ = false;
};

}  // namespace sl_ctrl

#endif  // SL_OBSERVER_H
