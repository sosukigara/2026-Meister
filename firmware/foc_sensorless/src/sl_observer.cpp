#include "sl_observer.h"

#include <cmath>

#include "sl_state_machine.h"

namespace sl_ctrl {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 6.28318530717958647692f;
constexpr float kSqrt3 = 1.73205080756887729352f;

float normalizeAngle2Pi(float rad) {
  if (!std::isfinite(rad)) return 0.0f;
  float a = std::fmod(rad, kTwoPi);
  if (a < 0.0f) a += kTwoPi;
  return a;
}

}  // namespace

float ActiveFluxOrtegaCore::fluxLinkageFromKv(float kv_rating, int pole_pairs) {
  if (!std::isfinite(kv_rating) || kv_rating <= 0.0f || pole_pairs <= 0) return 0.0f;
  return 60.0f / (kSqrt3 * kPi * kv_rating * static_cast<float>(pole_pairs) * 2.0f);
}

namespace {

ObserverParams sanitizeParams(ObserverParams p) {
  const ObserverParams def;
  if (p.pole_pairs < 1) p.pole_pairs = def.pole_pairs;
  if (!std::isfinite(p.r_ph_ohms) || p.r_ph_ohms <= 0.0f) p.r_ph_ohms = def.r_ph_ohms;
  if (!std::isfinite(p.r_extra_ohms) || p.r_extra_ohms < 0.0f) p.r_extra_ohms = 0.0f;
  if (!std::isfinite(p.ld_h) || p.ld_h < 0.0f) p.ld_h = def.ld_h;
  if (!std::isfinite(p.lq_h) || p.lq_h < 0.0f) p.lq_h = def.lq_h;
  if (!std::isfinite(p.flux_linkage_wb) || p.flux_linkage_wb <= 1e-5f) {
    p.flux_linkage_wb = def.flux_linkage_wb;
  }
  if (!std::isfinite(p.v_deadtime_v) || p.v_deadtime_v < 0.0f) p.v_deadtime_v = 0.0f;
  if (!std::isfinite(p.i_deadtime_thresh_a) || p.i_deadtime_thresh_a <= 1e-3f) {
    p.i_deadtime_thresh_a = def.i_deadtime_thresh_a;
  }
  if (!std::isfinite(p.ortega_gain_rad_s) || p.ortega_gain_rad_s < 0.0f) {
    p.ortega_gain_rad_s = def.ortega_gain_rad_s;
  }
  if (!std::isfinite(p.pll_bw_rad_s) || p.pll_bw_rad_s < 0.0f) p.pll_bw_rad_s = def.pll_bw_rad_s;
  if (!std::isfinite(p.pll_damping) || p.pll_damping < 0.0f) p.pll_damping = def.pll_damping;
  if (!std::isfinite(p.pll_enc_guide_gain_rad_s) || p.pll_enc_guide_gain_rad_s < 0.0f) {
    p.pll_enc_guide_gain_rad_s = 0.0f;
  }
  if (!std::isfinite(p.leso_gain_rad_s) || p.leso_gain_rad_s < 0.0f) p.leso_gain_rad_s = 0.0f;
  if (!std::isfinite(p.leso_limit_v) || p.leso_limit_v < 0.0f) p.leso_limit_v = 0.0f;
  if (!std::isfinite(p.max_elec_rad_s) || p.max_elec_rad_s <= 0.0f) {
    p.max_elec_rad_s = def.max_elec_rad_s;
  }
  return p;
}

}  // namespace

ActiveFluxOrtegaCore::ActiveFluxOrtegaCore() { reset(0.0f, 0.0f); }

ActiveFluxOrtegaCore::ActiveFluxOrtegaCore(const ObserverParams& params)
    : p_(sanitizeParams(params)) {
  reset(0.0f, 0.0f);
}

void ActiveFluxOrtegaCore::setParams(const ObserverParams& params) {
  p_ = sanitizeParams(params);
}

void ActiveFluxOrtegaCore::reset(float initial_elec_angle_rad, float initial_elec_omega_rad_s) {
  const float theta0 = normalizeAngle2Pi(initial_elec_angle_rad);
  const float psi = p_.flux_linkage_wb > 1e-5f ? p_.flux_linkage_wb : 0.003f;
  x_alpha_ = psi * std::cos(theta0);
  x_beta_ = psi * std::sin(theta0);
  theta_flux_ = theta0;
  theta_hat_ = theta0;
  omega_hat_ = clampValue(initial_elec_omega_rad_s, -p_.max_elec_rad_s, p_.max_elec_rad_s);
  flux_norm_ = psi;
  dist_d_v_ = 0.0f;
  flux_valid_ = false;
}

void ActiveFluxOrtegaCore::step(float u_alpha_v, float u_beta_v, float i_alpha_a, float i_beta_a,
                                float dt_s, float enc_elec_rad_s, bool enc_valid, float vin_scale) {
  if (!std::isfinite(u_alpha_v) || !std::isfinite(u_beta_v) || !std::isfinite(i_alpha_a) ||
      !std::isfinite(i_beta_a) || !std::isfinite(dt_s) || dt_s <= 1e-6f) {
    return;
  }
  const float psi_m = p_.flux_linkage_wb;
  if (psi_m <= 1e-5f) return;

  const float v_scale = std::isfinite(vin_scale)
                            ? clampValue(vin_scale, sl_cfg::kVinScaleMin, sl_cfg::kVinScaleMax)
                            : 1.0f;
  u_alpha_v *= v_scale;
  u_beta_v *= v_scale;

  const float dt = clampValue(dt_s, 1e-5f, 0.02f);
  const float r_eff = p_.r_ph_ohms + p_.r_extra_ohms;
  const float i_th = p_.i_deadtime_thresh_a > 1e-3f ? p_.i_deadtime_thresh_a : 0.15f;

  // Observer-side dead-time voltage compensation in 3-phase abc coordinates projected via Clarke
  // transform: avoids 6th-harmonic distortion from applying tanh directly to alpha/beta axes.
  constexpr float kSqrt3Over2 = 0.8660254037844386f;
  constexpr float kInvSqrt3 = 0.5773502691896257f;
  const float i_a = i_alpha_a;
  const float i_b = -0.5f * i_alpha_a + kSqrt3Over2 * i_beta_a;
  const float i_c = -0.5f * i_alpha_a - kSqrt3Over2 * i_beta_a;
  const float s_a = std::tanh(i_a / i_th);
  const float s_b = std::tanh(i_b / i_th);
  const float s_c = std::tanh(i_c / i_th);
  const float v_dt_eff = p_.v_deadtime_v * v_scale;
  const float v_dt_alpha = (2.0f / 3.0f) * v_dt_eff * (s_a - 0.5f * (s_b + s_c));
  const float v_dt_beta = kInvSqrt3 * v_dt_eff * (s_b - s_c);
  float u_a_eff = u_alpha_v - v_dt_alpha;
  float u_b_eff = u_beta_v - v_dt_beta;

  // Keep d-axis residual (dist_d_v_) diagnostic-only: subtracting it from u_a_eff/u_b_eff creates
  // positive feedback on any small angle lag (u_d_hat = -vq*sin(dtheta)), biasing theta_hat until
  // dist_d_v_ saturates.
  const float cos_t = std::cos(theta_hat_);
  const float sin_t = std::sin(theta_hat_);

  // Boldea Active Flux: eta = x - Lq * i turns salient IPMSM (Lq/Ld ~ 1.6) into fictitious SPMSM
  // whose active flux vector aligns directly with the rotor d-axis.
  const float eta_a = x_alpha_ - p_.lq_h * i_alpha_a;
  const float eta_b = x_beta_ - p_.lq_h * i_beta_a;
  const float eta_norm = std::hypot(eta_a, eta_b);
  const float eta_ratio = eta_norm / psi_m;

  // Normalized Ortega nonlinear correction pulls ||eta|| back to psi_m without pure-integrator drift.
  // Clamp dimensionless Euler step to +/-0.5 so high ortega_gain or slow loopFOC ticks never oscillate.
  const float norm_err =
      (!std::isfinite(eta_ratio) || eta_ratio >= 2.0f) ? -2.0f : clampValue(1.0f - eta_ratio * eta_ratio, -2.0f, 2.0f);
  const float ortega_step = clampValue(p_.ortega_gain_rad_s * norm_err * dt, -0.5f, 0.5f);

  x_alpha_ += (u_a_eff - r_eff * i_alpha_a) * dt + ortega_step * eta_a;
  x_beta_ += (u_b_eff - r_eff * i_beta_a) * dt + ortega_step * eta_b;

  // Hard safety clamp against extreme transients (> 2.5x rated flux).
  const float max_x = psi_m * 2.5f + p_.lq_h * 4.0f;
  x_alpha_ = clampValue(x_alpha_, -max_x, max_x);
  x_beta_ = clampValue(x_beta_, -max_x, max_x);

  // Recompute updated active flux for angle extraction.
  const float eta_a_new = x_alpha_ - p_.lq_h * i_alpha_a;
  const float eta_b_new = x_beta_ - p_.lq_h * i_beta_a;
  flux_norm_ = std::hypot(eta_a_new, eta_b_new);
  flux_valid_ = flux_norm_ >= (psi_m * 0.25f);

  // Predict theta_hat to the end of the step before comparing against theta_flux_(t+dt) so the
  // PLL does not accumulate a systematic +omega_e*dt phase lead at high electrical speeds.
  const float theta_pred = normalizeAngle2Pi(theta_hat_ + omega_hat_ * dt);

  float theta_err = 0.0f;
  if (flux_valid_) {
    theta_flux_ = normalizeAngle2Pi(std::atan2(eta_b_new, eta_a_new));
    theta_err = wrapAnglePi(theta_flux_ - theta_pred);
  }

  // Second-order PLL with low-bandwidth 1/20 AS5600 velocity guidance to prevent low-speed drift
  // and sudden phase flips under gear impact without injecting gearbox backlash into theta_hat_.
  const float kp = 2.0f * p_.pll_damping * p_.pll_bw_rad_s;
  const float ki = p_.pll_bw_rad_s * p_.pll_bw_rad_s;

  float enc_guide = 0.0f;
  if (enc_valid && std::isfinite(enc_elec_rad_s)) {
    const float enc_clamped = clampValue(enc_elec_rad_s, -p_.max_elec_rad_s, p_.max_elec_rad_s);
    enc_guide = p_.pll_enc_guide_gain_rad_s * (enc_clamped - omega_hat_);
  }

  const float pll_p_step = clampValue(kp * dt, 0.0f, 0.5f);
  omega_hat_ =
      clampValue(omega_hat_ + (ki * theta_err + enc_guide) * dt, -p_.max_elec_rad_s, p_.max_elec_rad_s);
  theta_hat_ = normalizeAngle2Pi(theta_pred + pll_p_step * theta_err);

  // Lightweight d-axis LESO: in steady state d-axis BEMF is zero, so u_d - R_eff*i_d + w_e*Lq*i_q
  // isolates unmodeled dead-time / resistance residual.
  if (flux_valid_ && p_.leso_gain_rad_s > 0.0f && p_.leso_limit_v > 0.0f) {
    const float u_d_cmd = u_alpha_v * cos_t + u_beta_v * sin_t;
    const float i_d = i_alpha_a * cos_t + i_beta_a * sin_t;
    const float i_q = -i_alpha_a * sin_t + i_beta_a * cos_t;
    const float u_d_dt = v_dt_alpha * cos_t + v_dt_beta * sin_t;
    const float d_residual = (u_d_cmd - u_d_dt) - r_eff * i_d + omega_hat_ * p_.lq_h * i_q;
    const float alpha_leso = clampValue(p_.leso_gain_rad_s * dt, 0.0f, 0.5f);
    dist_d_v_ = clampValue(dist_d_v_ + alpha_leso * (d_residual - dist_d_v_), -p_.leso_limit_v,
                           p_.leso_limit_v);
  }
}

}  // namespace sl_ctrl
