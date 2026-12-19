// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/active_suspension_core.hpp"

#include <algorithm>
#include <cmath>

namespace umeonigiri_autonomy {
namespace {

ActiveSuspensionConfig SanitizeConfig(ActiveSuspensionConfig cfg) {
  auto finite_or = [](double v, double fallback) {
    return std::isfinite(v) ? v : fallback;
  };
  cfg.max_rocker_rad = std::clamp(finite_or(cfg.max_rocker_rad, 0.5236), 0.0, 1.57);
  cfg.max_bogie_rad = std::clamp(finite_or(cfg.max_bogie_rad, 0.6109), 0.0, 1.57);
  cfg.max_susp_speed_rads = std::max(0.05, finite_or(cfg.max_susp_speed_rads, 1.5));
  cfg.min_forward_cmd_mps = std::max(0.0, finite_or(cfg.min_forward_cmd_mps, 0.05));
  cfg.max_turn_rate_rads = std::max(0.0, finite_or(cfg.max_turn_rate_rads, 0.25));
  cfg.stall_speed_ratio = std::clamp(finite_or(cfg.stall_speed_ratio, 0.35), 0.0, 1.0);
  cfg.stall_trigger_sec = std::max(0.01, finite_or(cfg.stall_trigger_sec, 0.30));
  cfg.speed_filter_alpha = std::clamp(finite_or(cfg.speed_filter_alpha, 0.25), 0.01, 1.0);
  cfg.front_lift_sec = std::max(0.01, finite_or(cfg.front_lift_sec, 0.90));
  cfg.mid_lift_sec = std::max(0.01, finite_or(cfg.mid_lift_sec, 0.90));
  cfg.rear_lift_sec = std::max(0.01, finite_or(cfg.rear_lift_sec, 0.80));
  cfg.settle_sec = std::max(0.01, finite_or(cfg.settle_sec, 0.40));
  cfg.front_lift_rocker_rad = finite_or(cfg.front_lift_rocker_rad, 0.0);
  cfg.front_lift_bogie_rad = finite_or(cfg.front_lift_bogie_rad, 0.0);
  cfg.mid_lift_rocker_rad = finite_or(cfg.mid_lift_rocker_rad, 0.0);
  cfg.mid_lift_bogie_rad = finite_or(cfg.mid_lift_bogie_rad, 0.0);
  cfg.rear_lift_rocker_rad = finite_or(cfg.rear_lift_rocker_rad, 0.0);
  cfg.rear_lift_bogie_rad = finite_or(cfg.rear_lift_bogie_rad, 0.0);
  return cfg;
}

}  // namespace

ActiveSuspensionCore::ActiveSuspensionCore(const ActiveSuspensionConfig& cfg)
    : cfg_(SanitizeConfig(cfg)) {}

void ActiveSuspensionCore::NotifyManualOverride(bool is_neutral_reset) {
  if (is_neutral_reset) {
    if (phase_ == SuspensionPhase::kManualHold) {
      Reset();
    }
    return;
  }
  phase_ = SuspensionPhase::kManualHold;
  phase_elapsed_sec_ = 0.0;
  stall_accum_sec_ = 0.0;
  need_neutral_publish_ = false;
}

void ActiveSuspensionCore::Reset() {
  phase_ = SuspensionPhase::kIdle;
  phase_elapsed_sec_ = 0.0;
  stall_accum_sec_ = 0.0;
  filtered_vx_mps_ = 0.0;
  need_neutral_publish_ = false;
  last_target_rad_ = {0.0, 0.0, 0.0, 0.0};
}

ActiveSuspensionOutput ActiveSuspensionCore::Step(const ActiveSuspensionInput& in) {
  ActiveSuspensionOutput out;
  const double dt = (std::isfinite(in.dt_sec) && in.dt_sec > 0.0) ? std::min(in.dt_sec, 1.0) : 0.0;

  if (phase_ == SuspensionPhase::kManualHold) {
    out.phase = phase_;
    out.should_publish = false;
    return out;
  }

  if (in.has_odom && std::isfinite(in.meas_vx_mps)) {
    const double a = cfg_.speed_filter_alpha;
    filtered_vx_mps_ = (1.0 - a) * filtered_vx_mps_ + a * in.meas_vx_mps;
  }

  const bool cmd_finite = std::isfinite(in.cmd_vx_mps) && std::isfinite(in.cmd_wz_rads);
  const bool forward_driving =
      cmd_finite &&
      in.cmd_vx_mps >= cfg_.min_forward_cmd_mps &&
      std::abs(in.cmd_wz_rads) <= cfg_.max_turn_rate_rads;

  if (phase_ == SuspensionPhase::kIdle) {
    if (in.has_odom && forward_driving &&
        filtered_vx_mps_ < cfg_.stall_speed_ratio * in.cmd_vx_mps) {
      stall_accum_sec_ += dt;
    } else {
      stall_accum_sec_ = std::max(0.0, stall_accum_sec_ - 2.0 * dt);
    }

    if (stall_accum_sec_ >= cfg_.stall_trigger_sec) {
      phase_ = SuspensionPhase::kFrontLift;
      phase_elapsed_sec_ = 0.0;
      stall_accum_sec_ = 0.0;
      need_neutral_publish_ = true;
      ++climb_cycles_;
    }
  } else {
    // Abort climb sequence to settle if driving stops/reverses or odom drops out.
    if (phase_ != SuspensionPhase::kSettle && (!in.has_odom || !forward_driving)) {
      phase_ = SuspensionPhase::kSettle;
      phase_elapsed_sec_ = 0.0;
    } else {
      phase_elapsed_sec_ += dt;
    }
    if (phase_ == SuspensionPhase::kFrontLift && phase_elapsed_sec_ >= cfg_.front_lift_sec) {
      phase_ = SuspensionPhase::kMidLift;
      phase_elapsed_sec_ = 0.0;
    } else if (phase_ == SuspensionPhase::kMidLift && phase_elapsed_sec_ >= cfg_.mid_lift_sec) {
      phase_ = SuspensionPhase::kRearLift;
      phase_elapsed_sec_ = 0.0;
    } else if (phase_ == SuspensionPhase::kRearLift && phase_elapsed_sec_ >= cfg_.rear_lift_sec) {
      phase_ = SuspensionPhase::kSettle;
      phase_elapsed_sec_ = 0.0;
    } else if (phase_ == SuspensionPhase::kSettle && phase_elapsed_sec_ >= cfg_.settle_sec) {
      phase_ = SuspensionPhase::kIdle;
      phase_elapsed_sec_ = 0.0;
    }
  }

  double rocker = 0.0;
  double bogie = 0.0;
  switch (phase_) {
    case SuspensionPhase::kFrontLift:
      rocker = cfg_.front_lift_rocker_rad;
      bogie = cfg_.front_lift_bogie_rad;
      out.should_publish = true;
      break;
    case SuspensionPhase::kMidLift:
      rocker = cfg_.mid_lift_rocker_rad;
      bogie = cfg_.mid_lift_bogie_rad;
      out.should_publish = true;
      break;
    case SuspensionPhase::kRearLift:
      rocker = cfg_.rear_lift_rocker_rad;
      bogie = cfg_.rear_lift_bogie_rad;
      out.should_publish = true;
      break;
    case SuspensionPhase::kSettle:
      out.should_publish = true;
      break;
    case SuspensionPhase::kIdle:
      if (need_neutral_publish_) {
        out.should_publish = true;
        need_neutral_publish_ = false;
      }
      break;
    case SuspensionPhase::kManualHold:
      out.should_publish = false;
      break;
  }

  rocker = std::clamp(rocker, -cfg_.max_rocker_rad, cfg_.max_rocker_rad);
  bogie = std::clamp(bogie, -cfg_.max_bogie_rad, cfg_.max_bogie_rad);
  std::array<double, 4> desired = {rocker, rocker, bogie, bogie};
  if (dt > 0.0 && out.should_publish) {
    const double max_step = cfg_.max_susp_speed_rads * dt;
    for (std::size_t i = 0; i < 4; ++i) {
      const double delta = std::clamp(desired[i] - last_target_rad_[i], -max_step, max_step);
      last_target_rad_[i] += delta;
    }
  } else if (out.should_publish) {
    last_target_rad_ = desired;
  }
  out.phase = phase_;
  out.target_rad = last_target_rad_;
  return out;
}

}  // namespace umeonigiri_autonomy
