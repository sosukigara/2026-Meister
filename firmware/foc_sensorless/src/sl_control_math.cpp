#include "sl_control_math.h"

#include <cmath>

#include "sl_config.h"
#include "sl_state_machine.h"

namespace sl_ctrl {

namespace {

constexpr float kTwoPi = 6.28318530717958647692f;
constexpr float kSqrt3 = 1.73205080756887729352f;

}  // namespace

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
  const float dt = clampValue(dt_s, 0.001f, 0.25f);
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

float computeOvpRegenScale(float vin_v) {
  // Fail-safe: cut regenerative braking completely on non-finite VIN readings.
  if (!std::isfinite(vin_v)) return 0.0f;
  if (vin_v <= sl_cfg::kVinOvpFoldbackStartV) return 1.0f;
  const float span = sl_cfg::kVinOvpFoldbackFullV - sl_cfg::kVinOvpFoldbackStartV;
  if (span <= 1e-3f) return 0.0f;
  return clampValue((sl_cfg::kVinOvpFoldbackFullV - vin_v) / span, 0.0f, 1.0f);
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

}  // namespace sl_ctrl
