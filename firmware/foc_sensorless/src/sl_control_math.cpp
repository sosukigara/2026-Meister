#include "sl_control_math.h"

#include <cmath>

#include "sl_config.h"
#include "sl_state_machine.h"

namespace sl_ctrl {

namespace {

constexpr float kTwoPi = 6.28318530717958647692f;
constexpr float kSqrt3 = 1.73205080756887729352f;

}  // namespace

float clampAlphaBetaDt(float dt_s) { return clampValue(dt_s, 0.001f, 0.25f); }

AlphaBetaFilter::AlphaBetaFilter(float alpha, float beta)
    : alpha_(clampValue(alpha, 0.0f, 1.0f)), beta_(clampValue(beta, 0.0f, 2.0f)) {}

void AlphaBetaFilter::reset(float pos_rad, float vel_rad_s) {
  pos_rad_ = std::isfinite(pos_rad) ? pos_rad : 0.0f;
  vel_rad_s_ = std::isfinite(vel_rad_s) ? vel_rad_s : 0.0f;
  initialized_ = true;
}

void AlphaBetaFilter::update(float meas_pos_rad, float dt_s) {
  if (!std::isfinite(meas_pos_rad) || !std::isfinite(dt_s) || dt_s <= 1e-5f) return;
  if (!initialized_) {
    reset(meas_pos_rad, 0.0f);
    return;
  }
  const float dt = clampAlphaBetaDt(dt_s);
  const float x_pred = pos_rad_ + vel_rad_s_ * dt;
  const float residual = meas_pos_rad - x_pred;
  const float next_pos = x_pred + alpha_ * residual;
  const float next_vel = vel_rad_s_ + (beta_ / dt) * residual;
  if (!std::isfinite(next_pos) || !std::isfinite(next_vel)) return;
  pos_rad_ = next_pos;
  vel_rad_s_ = next_vel;
}

ActivePowerDamper::ActivePowerDamper(float gain_rad_s_per_w, float lpf_hz, float max_delta_rad_s)
    : gain_rad_s_per_w_(std::isfinite(gain_rad_s_per_w) && gain_rad_s_per_w >= 0.0f ? gain_rad_s_per_w : 0.0f),
      lpf_hz_(std::isfinite(lpf_hz) && lpf_hz > 0.1f ? lpf_hz : 0.1f),
      max_delta_rad_s_(std::isfinite(max_delta_rad_s) && max_delta_rad_s >= 0.0f ? max_delta_rad_s : 0.0f) {}

void ActivePowerDamper::reset() {
  initialized_ = false;
  power_lpf_w_ = 0.0f;
  last_power_w_ = 0.0f;
  last_delta_w_ = 0.0f;
}

float ActivePowerDamper::update(float vq_v, float vd_v, float iq_a, float id_a, float r_eff_ohms,
                                float dt_s) {
  if (!std::isfinite(vq_v) || !std::isfinite(vd_v) || !std::isfinite(iq_a) ||
      !std::isfinite(id_a) || !std::isfinite(r_eff_ohms) || !std::isfinite(dt_s) || dt_s <= 1e-6f) {
    return 0.0f;
  }
  const float i_sq = iq_a * iq_a + id_a * id_a;
  const float p_mech = 1.5f * (vq_v * iq_a + vd_v * id_a) - 1.5f * r_eff_ohms * i_sq;
  if (!std::isfinite(p_mech)) {
    return 0.0f;
  }
  last_power_w_ = p_mech;

  if (!initialized_) {
    power_lpf_w_ = p_mech;
    last_delta_w_ = 0.0f;
    initialized_ = true;
    return 0.0f;
  }

  const float tau = 1.0f / (kTwoPi * (lpf_hz_ > 0.1f ? lpf_hz_ : 0.1f));
  const float alpha = clampValue(dt_s / (tau + dt_s), 0.0f, 1.0f);
  const float next_lpf = power_lpf_w_ + alpha * (p_mech - power_lpf_w_);
  const float next_delta = p_mech - next_lpf;
  if (!std::isfinite(next_lpf) || !std::isfinite(next_delta)) {
    return 0.0f;
  }
  power_lpf_w_ = next_lpf;
  last_delta_w_ = next_delta;

  return clampValue(-gain_rad_s_per_w_ * last_delta_w_, -max_delta_rad_s_, max_delta_rad_s_);
}

DqFeedForward computeDecouplingFeedForward(float motor_rad_s, int pole_pairs, float kv_rating,
                                           float ld_h, float lq_h, float id_a, float iq_a,
                                           float voltage_limit_v) {
  DqFeedForward ff;
  if (!std::isfinite(motor_rad_s) || !std::isfinite(kv_rating) || !std::isfinite(ld_h) ||
      !std::isfinite(lq_h) || !std::isfinite(id_a) || !std::isfinite(iq_a) ||
      !std::isfinite(voltage_limit_v) || pole_pairs <= 0 || voltage_limit_v <= 0.0f) {
    return ff;
  }

  const float omega_e = motor_rad_s * static_cast<float>(pole_pairs);
  const float bemf_v = (kv_rating > 0.0f)
                           ? (motor_rad_s * (60.0f / kTwoPi)) / (kv_rating * kSqrt3)
                           : 0.0f;

  const float ff_cap = voltage_limit_v * sl_cfg::kFeedForwardVoltageMaxRatio;
  const float vd_raw = -sl_cfg::kDecouplingFfScale * omega_e * lq_h * iq_a;
  const float vq_raw =
      sl_cfg::kDecouplingFfScale * omega_e * ld_h * id_a + sl_cfg::kBemfFfScale * bemf_v;

  ff.vd_v = clampValue(vd_raw, -ff_cap, ff_cap);
  ff.vq_v = clampValue(vq_raw, -ff_cap, ff_cap);
  return ff;
}

float computeAdaptiveIfCurrent(float cmd_motor_rad_s, float wheel_meas_rad_s, bool outer_loop_enabled,
                               bool as5600_ok, float active_power_w, float flux_linkage_wb,
                               int pole_pairs, float idle_a, float max_a) {
  const float clamped_max =
      clampValue(max_a, sl_cfg::kOpenLoopCurrentMinA, sl_cfg::kOpenLoopCurrentMaxA);
  const float clamped_idle = clampValue(idle_a, 0.0f, clamped_max);

  if (!outer_loop_enabled || !as5600_ok) {
    // Without AS5600 slip monitoring, keep full configured I/f current for safe bare-motor tests.
    return clamped_max;
  }
  if (!std::isfinite(cmd_motor_rad_s) || !std::isfinite(wheel_meas_rad_s)) {
    return clamped_max;
  }

  // Power-based load current estimate rises before wheel speed drops across the 1/20 gearbox.
  float power_cur = clamped_idle;
  const float abs_omega_m = std::fabs(cmd_motor_rad_s);
  if (std::isfinite(active_power_w) && active_power_w > 0.0f && abs_omega_m > 2.0f &&
      std::isfinite(flux_linkage_wb) && flux_linkage_wb > 1e-5f && pole_pairs > 0) {
    const float denom = 1.5f * static_cast<float>(pole_pairs) * flux_linkage_wb * abs_omega_m;
    if (std::isfinite(denom) && denom > 1e-6f) {
      const float iq_load = active_power_w / denom;
      if (std::isfinite(iq_load)) {
        power_cur = iq_load * sl_cfg::kIfLoadCurrentMargin;
      }
    }
  }

  const float cmd_wheel = cmd_motor_rad_s / sl_cfg::kGearRatio;
  const float err = std::fabs(cmd_wheel - wheel_meas_rad_s);
  const float eff_err = err > sl_cfg::kOpenLoopBoostDeadbandWheelRadS
                            ? (err - sl_cfg::kOpenLoopBoostDeadbandWheelRadS)
                            : 0.0f;
  const float enc_cur = clamped_idle + eff_err * sl_cfg::kOpenLoopBoostGainAPerWheelRadS;

  const float desired = power_cur > enc_cur ? power_cur : enc_cur;
  return clampValue(desired, clamped_idle, clamped_max);
}

float computeCosineSwitchingScale(float phase_err_rad) {
  if (!std::isfinite(phase_err_rad)) return 0.0f;
  const float c = std::fabs(std::cos(wrapAnglePi(phase_err_rad)));
  return clampValue(c, 0.15f, 1.0f);
}

float computeOvpRegenScale(float vin_v, const sl_cfg::PowerProfile& profile) {
  // Fail-safe: cut regenerative braking completely on non-finite VIN readings.
  if (!std::isfinite(vin_v)) return 0.0f;
  if (vin_v <= profile.vin_ovp_foldback_v) return 1.0f;
  const float span = profile.vin_ovp_hard_v - profile.vin_ovp_foldback_v;
  if (span <= 1e-3f) return 0.0f;
  return clampValue((profile.vin_ovp_hard_v - vin_v) / span, 0.0f, 1.0f);
}

IpdResult computeIpdElectricalAngle(const float peak_currents_6[6]) {
  IpdResult res;
  if (!peak_currents_6) return res;

  float mean_i = 0.0f;
  float cos2_sum = 0.0f;
  float sin2_sum = 0.0f;
  for (int k = 0; k < 6; ++k) {
    const float ik = peak_currents_6[k];
    if (!std::isfinite(ik) || ik < 0.0f) return res;
    mean_i += ik;
    const float theta = static_cast<float>(k) * (kTwoPi / 6.0f);
    cos2_sum += ik * std::cos(2.0f * theta);
    sin2_sum += ik * std::sin(2.0f * theta);
  }
  mean_i /= 6.0f;
  if (!std::isfinite(mean_i) || mean_i <= 1e-4f) return res;

  // 2nd-harmonic DFT extracts the low-inductance d-axis orientation modulo pi.
  const float mag2 = std::hypot(cos2_sum, sin2_sum) / 3.0f;
  if (!std::isfinite(mag2)) return res;
  res.confidence = clampValue(mag2 / mean_i, 0.0f, 1.0f);
  float axis_rad = 0.5f * std::atan2(sin2_sum, cos2_sum);
  if (axis_rad < 0.0f) axis_rad += kTwoPi * 0.5f;

  // 1st-harmonic projection resolves 180-deg N/S polarity via magnetic saturation along +d.
  float pol_sum = 0.0f;
  for (int k = 0; k < 6; ++k) {
    const float theta = static_cast<float>(k) * (kTwoPi / 6.0f);
    pol_sum += peak_currents_6[k] * std::cos(theta - axis_rad);
  }
  if (!std::isfinite(pol_sum)) return res;
  float angle = (pol_sum >= 0.0f) ? axis_rad : (axis_rad + kTwoPi * 0.5f);
  angle = std::fmod(angle, kTwoPi);
  if (angle < 0.0f) angle += kTwoPi;

  res.elec_angle_rad = angle;
  res.valid = res.confidence >= sl_cfg::kIpdMinConfidence;
  return res;
}

float computePeakPhaseCurrent(float ia, float ib) {
  if (!std::isfinite(ia) || !std::isfinite(ib)) return INFINITY;
  const float a = std::fabs(ia);
  const float b = std::fabs(ib);
  const float c = std::fabs(ia + ib);
  if (!std::isfinite(c)) return INFINITY;
  float m = a > b ? a : b;
  return c > m ? c : m;
}

float computeBemfFeedForwardVolts(float motor_rad_s, float kv_rating, float voltage_limit_v) {
  if (!std::isfinite(motor_rad_s) || !std::isfinite(kv_rating) || !std::isfinite(voltage_limit_v) ||
      kv_rating <= 0.0f || voltage_limit_v <= 0.0f) {
    return 0.0f;
  }
  const float bemf_v = (motor_rad_s * (60.0f / kTwoPi)) / (kv_rating * kSqrt3);
  const float ff_cap = voltage_limit_v * sl_cfg::kFeedForwardVoltageMaxRatio;
  return clampValue(sl_cfg::kBemfFfScale * bemf_v, -ff_cap, ff_cap);
}

DqFeedForward computeDeadTimeDqComp(float id_a, float iq_a, float elec_angle_rad,
                                    float v_deadtime_v, float i_thresh_a) {
  DqFeedForward comp;
  if (!std::isfinite(id_a) || !std::isfinite(iq_a) || !std::isfinite(elec_angle_rad) ||
      !std::isfinite(v_deadtime_v) || !std::isfinite(i_thresh_a) ||
      v_deadtime_v <= 0.0f || i_thresh_a <= 1e-3f) {
    return comp;
  }
  const float c = std::cos(elec_angle_rad);
  const float s = std::sin(elec_angle_rad);
  const float i_alpha = id_a * c - iq_a * s;
  const float i_beta = id_a * s + iq_a * c;

  constexpr float kSqrt3Over2 = 0.8660254037844386f;
  constexpr float kInvSqrt3 = 0.5773502691896257f;
  const float i_a = i_alpha;
  const float i_b = -0.5f * i_alpha + kSqrt3Over2 * i_beta;
  const float i_c = -0.5f * i_alpha - kSqrt3Over2 * i_beta;
  // Fast Pade [3/2] tanh approximation (<0.4% error on [-3, 3], avoids libm tanh per FOC tick).
  auto fast_tanh = [](float x) -> float {
    if (x >= 3.0f) return 1.0f;
    if (x <= -3.0f) return -1.0f;
    const float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
  };
  const float inv_thresh = 1.0f / i_thresh_a;
  const float s_a = fast_tanh(i_a * inv_thresh);
  const float s_b = fast_tanh(i_b * inv_thresh);
  const float s_c = fast_tanh(i_c * inv_thresh);

  const float v_alpha = (2.0f / 3.0f) * v_deadtime_v * (s_a - 0.5f * (s_b + s_c));
  const float v_beta = kInvSqrt3 * v_deadtime_v * (s_b - s_c);
  comp.vd_v = v_alpha * c + v_beta * s;
  comp.vq_v = -v_alpha * s + v_beta * c;
  return comp;
}

float computeMtpaId(float iq_a, float psi_m_wb, float ld_h, float lq_h, float max_neg_id_a,
                    float current_limit_a) {
  if (!std::isfinite(iq_a) || !std::isfinite(psi_m_wb) || !std::isfinite(ld_h) ||
      !std::isfinite(lq_h) || !std::isfinite(max_neg_id_a) || !std::isfinite(current_limit_a) ||
      psi_m_wb <= 1e-5f || max_neg_id_a <= 0.0f || current_limit_a <= 0.0f) {
    return 0.0f;
  }
  const float delta_l = ld_h - lq_h;  // Negative for salient IPMSM (Ld < Lq)
  if (delta_l >= -1e-7f) return 0.0f;
  const float disc = psi_m_wb * psi_m_wb + 4.0f * delta_l * delta_l * iq_a * iq_a;
  if (!std::isfinite(disc) || disc < 0.0f) return 0.0f;
  // Exact iq-parameterized MTPA for salient IPMSM (Ld < Lq):
  // id* = (psi_m - sqrt(psi_m^2 + 4*(Lq-Ld)^2*iq^2)) / (2*(Lq-Ld)) <= 0.
  const float id_opt = (psi_m_wb - std::sqrt(disc)) / (2.0f * (lq_h - ld_h));
  if (!std::isfinite(id_opt)) return 0.0f;

  // Enforce both max_neg_id_a and the current circle id^2 + iq^2 <= current_limit_a^2.
  const float iq_sq = iq_a * iq_a;
  const float lim_sq = current_limit_a * current_limit_a;
  const float circle_max_id = (lim_sq > iq_sq) ? std::sqrt(lim_sq - iq_sq) : 0.0f;
  const float allowed_neg = max_neg_id_a < circle_max_id ? max_neg_id_a : circle_max_id;
  return clampValue(id_opt, -allowed_neg, 0.0f);
}

float computeIfSlipSlowbackScale(float cmd_motor_rad_s, float wheel_meas_rad_s,
                                 bool outer_loop_enabled, bool as5600_ok) {
  if (!outer_loop_enabled || !as5600_ok || !std::isfinite(cmd_motor_rad_s) ||
      !std::isfinite(wheel_meas_rad_s)) {
    return 1.0f;
  }
  const float cmd_wheel = cmd_motor_rad_s / sl_cfg::kGearRatio;
  const float abs_cmd = std::fabs(cmd_wheel);
  if (abs_cmd < sl_cfg::kStallCmdMinWheelRadS) return 1.0f;

  // Measure positive lag along commanded direction (overspeed does not trigger slowback).
  const float signed_meas = (cmd_wheel >= 0.0f) ? wheel_meas_rad_s : -wheel_meas_rad_s;
  const float lag = abs_cmd - signed_meas;
  if (lag <= sl_cfg::kIfSlipSlowbackThreshWheelRadS) return 1.0f;

  const float excess = lag - sl_cfg::kIfSlipSlowbackThreshWheelRadS;
  const float reduction = sl_cfg::kIfSlipSlowbackGain * (excess / abs_cmd);
  return clampValue(1.0f - reduction, sl_cfg::kIfSlipSlowbackMinScale, 1.0f);
}

FluxDeadTimeIdResult computeFluxAndDeadTimeFromTwoPoint(float w1_mech_rad_s, float v1_bemf_v,
                                                        float v1_dt_nom_v, float w2_mech_rad_s,
                                                        float v2_bemf_v, float v2_dt_nom_v,
                                                        int pole_pairs) {
  FluxDeadTimeIdResult res;
  if (!std::isfinite(w1_mech_rad_s) || !std::isfinite(v1_bemf_v) || !std::isfinite(v1_dt_nom_v) ||
      !std::isfinite(w2_mech_rad_s) || !std::isfinite(v2_bemf_v) || !std::isfinite(v2_dt_nom_v) ||
      pole_pairs < 1) {
    return res;
  }
  const float w1_e = std::fabs(w1_mech_rad_s) * static_cast<float>(pole_pairs);
  const float w2_e = std::fabs(w2_mech_rad_s) * static_cast<float>(pole_pairs);
  const float dw_e = w2_e - w1_e;
  if (std::fabs(dw_e) < 50.0f) return res;

  const float psi = (v2_bemf_v - v1_bemf_v) / dw_e;
  // Extrapolate q-axis residual to w=0 to separate constant dead-time drop from viscous friction;
  // fall back to the 2-point average if measurement noise makes the slope negative.
  const float v_dt_extrap = (v2_dt_nom_v >= v1_dt_nom_v)
                                ? (v1_dt_nom_v - (v2_dt_nom_v - v1_dt_nom_v) * (w1_e / dw_e))
                                : (0.5f * (v1_dt_nom_v + v2_dt_nom_v));
  if (!std::isfinite(psi) || !std::isfinite(v_dt_extrap) || psi < 0.0005f || psi > 0.05f) {
    return res;
  }
  const float kv = 60.0f / (kSqrt3 * (kTwoPi * 0.5f) * psi * static_cast<float>(pole_pairs) * 2.0f);
  if (!std::isfinite(kv) || kv < 5.0f || kv > 5000.0f) return res;

  res.flux_linkage_wb = psi;
  res.kv_rating = kv;
  res.v_deadtime_v = clampValue(v_dt_extrap, sl_cfg::kDeadTimeVoltsMin, sl_cfg::kDeadTimeVoltsMax);
  res.valid = true;
  return res;
}

DualFeedbackSpeedController::DualFeedbackSpeedController(float kp, float ki, float kb,
                                                         float iq_slew_a_per_s)
    : kp_(std::isfinite(kp) && kp >= 0.0f ? kp : 0.0f),
      ki_(std::isfinite(ki) && ki >= 0.0f ? ki : 0.0f),
      kb_(std::isfinite(kb) && kb >= 0.0f ? kb : 0.0f),
      iq_slew_a_per_s_(std::isfinite(iq_slew_a_per_s) && iq_slew_a_per_s > 0.0f ? iq_slew_a_per_s
                                                                                : 25.0f) {}

void DualFeedbackSpeedController::reset(float initial_iq_a) {
  const float init = std::isfinite(initial_iq_a) ? initial_iq_a : 0.0f;
  integrator_ = init;
  last_iq_ = init;
}

float DualFeedbackSpeedController::update(float cmd_motor_rad_s, float obs_motor_rad_s,
                                          float wheel_meas_rad_s, bool use_as5600_i,
                                          float iq_limit_a, float dt_s) {
  if (!std::isfinite(iq_limit_a) || iq_limit_a <= 0.0f) {
    last_iq_ = 0.0f;
    return 0.0f;
  }
  if (!std::isfinite(cmd_motor_rad_s) || !std::isfinite(obs_motor_rad_s) ||
      !std::isfinite(dt_s) || dt_s <= 1e-6f) {
    return clampValue(last_iq_, -iq_limit_a, iq_limit_a);
  }
  const float dt = clampValue(dt_s, 1e-5f, 0.05f);
  const float lim = std::fabs(iq_limit_a);

  const float err_p = cmd_motor_rad_s - obs_motor_rad_s;
  const bool enc_ok = use_as5600_i && std::isfinite(wheel_meas_rad_s);
  const float err_i = enc_ok ? (cmd_motor_rad_s - wheel_meas_rad_s * sl_cfg::kGearRatio) : err_p;

  const float iq_unsat = kp_ * err_p + integrator_;
  const float iq_sat = clampValue(iq_unsat, -lim, lim);

  // Back-calculation anti-windup keeps integrator from winding up against 12 V 6 A / VIN limits.
  integrator_ = clampValue(integrator_ + (ki_ * err_i + kb_ * (iq_sat - iq_unsat)) * dt, -lim, lim);

  const float iq_raw = clampValue(kp_ * err_p + integrator_, -lim, lim);
  const float max_delta = iq_slew_a_per_s_ * dt;
  const float diff = iq_raw - last_iq_;
  if (diff > max_delta) {
    last_iq_ += max_delta;
  } else if (diff < -max_delta) {
    last_iq_ -= max_delta;
  } else {
    last_iq_ = iq_raw;
  }
  last_iq_ = clampValue(last_iq_, -lim, lim);
  return last_iq_;
}

}  // namespace sl_ctrl
