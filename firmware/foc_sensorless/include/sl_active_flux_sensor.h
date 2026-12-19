#ifndef SL_ACTIVE_FLUX_SENSOR_H
#define SL_ACTIVE_FLUX_SENSOR_H

#include <Arduino.h>
#include <SimpleFOC.h>

#include <cmath>

#include "sl_config.h"
#include "sl_observer.h"

// SimpleFOC Sensor adapter wrapping ActiveFluxOrtegaCore so BLDCMotor::linkSensor() receives
// drift-free Active-Flux Ortega electrical angle and smooth 2nd-order PLL mechanical velocity.
class ActiveFluxOrtegaSensor : public Sensor {
 public:
  explicit ActiveFluxOrtegaSensor(const FOCMotor& motor) : motor_(motor) {
    syncParamsFromMotor();
  }

  void init() override {
    this->Sensor::init();
    resetState();
  }

  void syncParamsFromMotor() {
    sl_ctrl::ObserverParams p = core_.params();
    p.pole_pairs = motor_.pole_pairs > 0 ? motor_.pole_pairs : sl_cfg::kDefaultPolePairs;
    p.r_ph_ohms = motor_.phase_resistance > 0.0f ? motor_.phase_resistance
                                                 : sl_cfg::kDefaultPhaseResistanceOhms;
    p.r_extra_ohms = sl_cfg::kExtraResistanceOhms;
    p.ld_h = (std::isfinite(motor_.axis_inductance.d) && motor_.axis_inductance.d > 0.0f)
                 ? motor_.axis_inductance.d
                 : sl_cfg::kDefaultLdH;
    p.lq_h = (std::isfinite(motor_.axis_inductance.q) && motor_.axis_inductance.q > 0.0f)
                 ? motor_.axis_inductance.q
                 : (motor_.phase_inductance > 0.0f ? motor_.phase_inductance : sl_cfg::kDefaultLqH);
    const float kv = motor_.KV_rating > 0.0f ? motor_.KV_rating : sl_cfg::kDefaultKvRating;
    p.flux_linkage_wb = sl_ctrl::ActiveFluxOrtegaCore::fluxLinkageFromKv(kv, p.pole_pairs);
    p.v_deadtime_v = v_deadtime_v_;
    p.i_deadtime_thresh_a = sl_cfg::kDeadTimeCurrentThreshA;
    p.ortega_gain_rad_s = ortega_gain_rad_s_;
    p.pll_bw_rad_s = sl_cfg::kPllBandwidthRadS;
    p.pll_damping = sl_cfg::kPllDamping;
    p.pll_enc_guide_gain_rad_s = sl_cfg::kPllEncGuideGainRadS;
    p.leso_gain_rad_s = sl_cfg::kLesoDisturbanceGainRadS;
    p.leso_limit_v = sl_cfg::kLesoDisturbanceLimitV;
    p.max_elec_rad_s = sl_cfg::kMaxMotorRps * _2PI * static_cast<float>(p.pole_pairs) * 1.5f;
    core_.setParams(p);
  }

  void setDeadTimeVolts(float v_dt) {
    v_deadtime_v_ = v_dt;
    syncParamsFromMotor();
  }

  float deadTimeVolts() const { return v_deadtime_v_; }

  void setOrtegaGain(float gain_rad_s) {
    ortega_gain_rad_s_ = gain_rad_s;
    syncParamsFromMotor();
  }

  float ortegaGain() const { return ortega_gain_rad_s_; }

  void setEncoderGuidance(float wheel_vel_rad_s, bool valid) {
    const int pp = motor_.pole_pairs > 0 ? motor_.pole_pairs : sl_cfg::kDefaultPolePairs;
    enc_valid_ = valid && std::isfinite(wheel_vel_rad_s);
    enc_elec_rad_s_ =
        enc_valid_ ? (wheel_vel_rad_s * sl_cfg::kGearRatio * static_cast<float>(pp)) : 0.0f;
  }

  void setVinScale(float vin_scale) {
    if (!std::isfinite(vin_scale)) {
      vin_scale_ = 1.0f;
    } else if (vin_scale < sl_cfg::kVinScaleMin) {
      vin_scale_ = sl_cfg::kVinScaleMin;
    } else if (vin_scale > sl_cfg::kVinScaleMax) {
      vin_scale_ = sl_cfg::kVinScaleMax;
    } else {
      vin_scale_ = vin_scale;
    }
  }

  void resetState(float initial_elec_angle_rad = 0.0f, float initial_elec_omega_rad_s = 0.0f) {
    syncParamsFromMotor();
    core_.reset(initial_elec_angle_rad, initial_elec_omega_rad_s);
    electrical_angle = core_.electricalAngleRad();
    electrical_angle_prev = electrical_angle;
    const int pp = motor_.pole_pairs > 0 ? motor_.pole_pairs : sl_cfg::kDefaultPolePairs;
    angle_track_ = electrical_angle;
    velocity = core_.omegaMechRadS();
    angle_prev = angle_track_ / static_cast<float>(pp);
    vel_angle_prev = angle_prev;
    full_rotations = 0;
    vel_full_rotations = 0;
    const long now_us = _micros();
    angle_prev_ts = now_us;
    vel_angle_prev_ts = now_us;
  }

  void update() override {
    if (!motor_.current_sense) return;
    const long now_us = _micros();
    const uint32_t dt_us = static_cast<uint32_t>(now_us) - static_cast<uint32_t>(angle_prev_ts);
    if (dt_us == 0u) return;
    angle_prev_ts = now_us;
    if (dt_us > 0x80000000u) return;
    float dt = static_cast<float>(dt_us) * 1e-6f;
    if (dt > 0.5f) dt = 1e-3f;

    const PhaseCurrent_s current = motor_.current_sense->getPhaseCurrents();
    const ABCurrent_s ab = motor_.current_sense->getABCurrents(current);

    core_.step(motor_.Ualpha, motor_.Ubeta, ab.alpha, ab.beta, dt, enc_elec_rad_s_, enc_valid_,
               vin_scale_);
    electrical_angle = core_.electricalAngleRad();

    float d_elec = electrical_angle - electrical_angle_prev;
    if (!std::isfinite(d_elec)) {
      d_elec = 0.0f;
    } else if (fabsf(d_elec) > _2PI * 0.5f) {
      d_elec += (d_elec > 0.0f) ? -_2PI : _2PI;
    }
    angle_track_ += d_elec;

    const int pp = motor_.pole_pairs > 0 ? motor_.pole_pairs : sl_cfg::kDefaultPolePairs;
    const float full_rot_elec = _2PI * static_cast<float>(pp);
    if (!std::isfinite(angle_track_)) {
      angle_track_ = electrical_angle;
    } else if (angle_track_ >= full_rot_elec || angle_track_ < 0.0f) {
      const float turns = std::floor(angle_track_ / full_rot_elec);
      if (std::isfinite(turns)) {
        full_rotations += static_cast<int32_t>(turns);
        angle_track_ -= turns * full_rot_elec;
      } else {
        angle_track_ = electrical_angle;
      }
    }
    angle_prev = angle_track_ / static_cast<float>(pp);
    electrical_angle_prev = electrical_angle;
    velocity = core_.omegaMechRadS();
  }

  float getVelocity() override { return core_.omegaMechRadS(); }

  const sl_ctrl::ActiveFluxOrtegaCore& core() const { return core_; }

  float electrical_angle = 0.0f;
  float electrical_angle_prev = 0.0f;

 protected:
  float getSensorAngle() override { return angle_prev; }

 private:
  const FOCMotor& motor_;
  sl_ctrl::ActiveFluxOrtegaCore core_;
  float v_deadtime_v_ = sl_cfg::kDeadTimeVoltsDefault;
  float ortega_gain_rad_s_ = sl_cfg::kOrtegaGainRadS;
  float enc_elec_rad_s_ = 0.0f;
  bool enc_valid_ = false;
  float vin_scale_ = 1.0f;
  float angle_track_ = 0.0f;
};

#endif  // SL_ACTIVE_FLUX_SENSOR_H
