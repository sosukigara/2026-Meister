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
  cfg.min_forward_cmd_mps = std::max(0.0, finite_or(cfg.min_forward_cmd_mps, 0.10));
  cfg.max_turn_rate_rads = std::max(0.0, finite_or(cfg.max_turn_rate_rads, 0.25));
  cfg.stall_speed_ratio = std::clamp(finite_or(cfg.stall_speed_ratio, 0.20), 0.0, 1.0);
  cfg.stall_trigger_sec = std::max(0.01, finite_or(cfg.stall_trigger_sec, 0.85));
  cfg.pitch_trigger_rad = std::clamp(finite_or(cfg.pitch_trigger_rad, 0.10), 0.02, 0.75);
  cfg.pitch_stall_trigger_sec =
      std::clamp(finite_or(cfg.pitch_stall_trigger_sec, 0.30), 0.01, cfg.stall_trigger_sec);
  cfg.post_turn_grace_sec = std::max(0.0, finite_or(cfg.post_turn_grace_sec, 0.80));
  cfg.speed_filter_alpha = std::clamp(finite_or(cfg.speed_filter_alpha, 0.25), 0.01, 1.0);
  cfg.front_lift_sec = std::max(0.01, finite_or(cfg.front_lift_sec, 0.90));
  cfg.mid_lift_sec = std::max(0.01, finite_or(cfg.mid_lift_sec, 0.90));
  cfg.rear_lift_sec = std::max(0.01, finite_or(cfg.rear_lift_sec, 0.80));
  cfg.settle_sec = std::max(0.01, finite_or(cfg.settle_sec, 0.40));
  cfg.min_phase_sec = std::clamp(finite_or(cfg.min_phase_sec, 0.25), 0.01, 5.0);
  cfg.front_lift_dist_m = std::max(0.0, finite_or(cfg.front_lift_dist_m, 0.30));
  cfg.mid_lift_dist_m = std::max(0.0, finite_or(cfg.mid_lift_dist_m, 0.30));
  cfg.rear_lift_dist_m = std::max(0.0, finite_or(cfg.rear_lift_dist_m, 0.30));
  cfg.abort_loss_sec = std::max(0.0, finite_or(cfg.abort_loss_sec, 0.50));
  cfg.cycle_cooldown_sec = std::max(0.0, finite_or(cfg.cycle_cooldown_sec, 1.50));
  for (double& sign : cfg.axis_sign) {
    sign = (std::isfinite(sign) && sign < 0.0) ? -1.0 : 1.0;
  }
  cfg.front_lift_rocker_rad = finite_or(cfg.front_lift_rocker_rad, 0.0);
  cfg.front_lift_bogie_rad = finite_or(cfg.front_lift_bogie_rad, 0.0);
  cfg.mid_lift_rocker_rad = finite_or(cfg.mid_lift_rocker_rad, 0.0);
  cfg.mid_lift_bogie_rad = finite_or(cfg.mid_lift_bogie_rad, 0.0);
  cfg.rear_lift_rocker_rad = finite_or(cfg.rear_lift_rocker_rad, 0.0);
  cfg.rear_lift_bogie_rad = finite_or(cfg.rear_lift_bogie_rad, 0.0);
  cfg.roll_level_gain = std::clamp(finite_or(cfg.roll_level_gain, 0.35), 0.0, 2.0);
  cfg.roll_deadband_rad = std::clamp(finite_or(cfg.roll_deadband_rad, 0.035), 0.0, 0.5);
  cfg.max_roll_trim_rad = std::clamp(finite_or(cfg.max_roll_trim_rad, 0.20), 0.0, cfg.max_rocker_rad);
  cfg.roll_filter_alpha = std::clamp(finite_or(cfg.roll_filter_alpha, 0.30), 0.01, 1.0);
  cfg.roll_bogie_ratio = std::clamp(finite_or(cfg.roll_bogie_ratio, 0.50), 0.0, 1.0);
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
  phase_travel_m_ = 0.0;
  stall_accum_sec_ = 0.0;
  need_neutral_publish_ = false;
}

void ActiveSuspensionCore::Reset() {
  phase_ = SuspensionPhase::kIdle;
  phase_elapsed_sec_ = 0.0;
  phase_travel_m_ = 0.0;
  stall_accum_sec_ = 0.0;
  abort_accum_sec_ = 0.0;
  cooldown_rem_sec_ = 0.0;
  turn_grace_rem_sec_ = 0.0;
  filtered_vx_mps_ = 0.0;
  filtered_roll_rad_ = 0.0;
  need_neutral_publish_ = false;
}

ActiveSuspensionOutput ActiveSuspensionCore::Step(const ActiveSuspensionInput& in) {
  ActiveSuspensionOutput out;
  if (!cfg_.enabled || !cfg_.geometry_verified) {
    // Fail closed: keep gait state frozen and emit nothing until both gates are opened.
    out.phase = phase_;
    return out;
  }
  const double dt = (std::isfinite(in.dt_sec) && in.dt_sec > 0.0) ? std::min(in.dt_sec, 1.0) : 0.0;

  if (phase_ == SuspensionPhase::kManualHold) {
    out.phase = phase_;
    out.should_publish = false;
    return out;
  }

  if (in.has_odom && std::isfinite(in.meas_vx_mps)) {
    const double a = cfg_.speed_filter_alpha;
    filtered_vx_mps_ = (1.0 - a) * filtered_vx_mps_ + a * in.meas_vx_mps;
  } else if (dt > 0.0) {
    // Decay stale velocity estimate toward zero when odom drops out so stall detection stays accurate.
    filtered_vx_mps_ *= std::exp(-3.0 * dt);
    if (std::abs(filtered_vx_mps_) < 1e-3) {
      filtered_vx_mps_ = 0.0;
    }
  }

  if (in.has_imu && std::isfinite(in.roll_rad)) {
    const double ar = cfg_.roll_filter_alpha;
    filtered_roll_rad_ = (1.0 - ar) * filtered_roll_rad_ + ar * in.roll_rad;
  } else if (dt > 0.0) {
    filtered_roll_rad_ *= std::exp(-3.0 * dt);
    if (std::abs(filtered_roll_rad_) < 1e-4) {
      filtered_roll_rad_ = 0.0;
    }
  }

  const bool cmd_finite = std::isfinite(in.cmd_vx_mps) && std::isfinite(in.cmd_wz_rads);
  const bool turning_sharply = cmd_finite && std::abs(in.cmd_wz_rads) > cfg_.max_turn_rate_rads;
  if (turning_sharply) {
    // 4WS forks slew up to +/-60 deg during pivot/sharp turns; hold off stall detection until forks realign.
    turn_grace_rem_sec_ = cfg_.post_turn_grace_sec;
  } else if (turn_grace_rem_sec_ > 0.0) {
    turn_grace_rem_sec_ = std::max(0.0, turn_grace_rem_sec_ - dt);
  }
  const bool forward_driving =
      cmd_finite &&
      in.cmd_vx_mps >= cfg_.min_forward_cmd_mps &&
      std::abs(in.cmd_wz_rads) <= cfg_.max_turn_rate_rads;

  if (phase_ == SuspensionPhase::kIdle) {
    if (cooldown_rem_sec_ > 0.0) {
      cooldown_rem_sec_ = std::max(0.0, cooldown_rem_sec_ - dt);
    }
    if (cooldown_rem_sec_ <= 0.0 && turn_grace_rem_sec_ <= 0.0 && in.has_odom && forward_driving &&
        filtered_vx_mps_ < cfg_.stall_speed_ratio * in.cmd_vx_mps) {
      stall_accum_sec_ += dt;
    } else {
      stall_accum_sec_ = std::max(0.0, stall_accum_sec_ - 2.0 * dt);
    }

    const bool pitch_step_contact =
        in.has_imu && std::isfinite(in.pitch_rad) &&
        std::abs(in.pitch_rad) >= cfg_.pitch_trigger_rad;
    const double effective_stall_trigger_sec =
        pitch_step_contact ? cfg_.pitch_stall_trigger_sec : cfg_.stall_trigger_sec;

    if (stall_accum_sec_ >= effective_stall_trigger_sec) {
      phase_ = SuspensionPhase::kFrontLift;
      phase_elapsed_sec_ = 0.0;
      phase_travel_m_ = 0.0;
      stall_accum_sec_ = 0.0;
      abort_accum_sec_ = 0.0;
      need_neutral_publish_ = true;
      ++climb_cycles_;
    }
  } else {
    phase_elapsed_sec_ += dt;
    if (in.has_odom && std::isfinite(in.meas_vx_mps) && in.meas_vx_mps > 0.0) {
      phase_travel_m_ += in.meas_vx_mps * dt;
    }
    // Abort active lift phases back to neutral settle if forward drive or odom is lost.
    if (phase_ != SuspensionPhase::kSettle) {
      if (!in.has_odom || !forward_driving) {
        abort_accum_sec_ += dt;
        if (abort_accum_sec_ >= cfg_.abort_loss_sec) {
          phase_ = SuspensionPhase::kSettle;
          phase_elapsed_sec_ = 0.0;
          phase_travel_m_ = 0.0;
          abort_accum_sec_ = 0.0;
        }
      } else {
        abort_accum_sec_ = 0.0;
      }
    }
    auto phase_done = [&](double max_sec, double target_dist_m) -> bool {
      if (phase_elapsed_sec_ >= max_sec) {
        return true;
      }
      return target_dist_m > 0.0 && phase_elapsed_sec_ >= cfg_.min_phase_sec &&
             phase_travel_m_ >= target_dist_m;
    };
    if (phase_ == SuspensionPhase::kFrontLift &&
        phase_done(cfg_.front_lift_sec, cfg_.front_lift_dist_m)) {
      phase_ = SuspensionPhase::kMidLift;
      phase_elapsed_sec_ = 0.0;
      phase_travel_m_ = 0.0;
    } else if (phase_ == SuspensionPhase::kMidLift &&
               phase_done(cfg_.mid_lift_sec, cfg_.mid_lift_dist_m)) {
      phase_ = SuspensionPhase::kRearLift;
      phase_elapsed_sec_ = 0.0;
      phase_travel_m_ = 0.0;
    } else if (phase_ == SuspensionPhase::kRearLift &&
               phase_done(cfg_.rear_lift_sec, cfg_.rear_lift_dist_m)) {
      phase_ = SuspensionPhase::kSettle;
      phase_elapsed_sec_ = 0.0;
      phase_travel_m_ = 0.0;
    } else if (phase_ == SuspensionPhase::kSettle && phase_elapsed_sec_ >= cfg_.settle_sec) {
      phase_ = SuspensionPhase::kIdle;
      phase_elapsed_sec_ = 0.0;
      phase_travel_m_ = 0.0;
      cooldown_rem_sec_ = cfg_.cycle_cooldown_sec;
    }
  }

  double rocker_roll_trim = 0.0;
  if (cfg_.roll_level_gain > 0.0 && cfg_.max_roll_trim_rad > 0.0 &&
      std::abs(filtered_roll_rad_) > cfg_.roll_deadband_rad) {
    const double roll_err =
        filtered_roll_rad_ - std::copysign(cfg_.roll_deadband_rad, filtered_roll_rad_);
    rocker_roll_trim =
        std::clamp(cfg_.roll_level_gain * roll_err, -cfg_.max_roll_trim_rad, cfg_.max_roll_trim_rad);
  }
  const double bogie_roll_trim =
      std::clamp(rocker_roll_trim * cfg_.roll_bogie_ratio, -cfg_.max_roll_trim_rad, cfg_.max_roll_trim_rad);
  const bool roll_active = std::abs(rocker_roll_trim) > 1e-4;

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
      if (roll_active) {
        out.should_publish = true;
        need_neutral_publish_ = true;
      } else if (need_neutral_publish_) {
        out.should_publish = true;
        need_neutral_publish_ = false;
      }
      break;
    case SuspensionPhase::kManualHold:
      out.should_publish = false;
      break;
  }

  const double rocker_l = std::clamp(rocker + rocker_roll_trim, -cfg_.max_rocker_rad, cfg_.max_rocker_rad);
  const double rocker_r = std::clamp(rocker - rocker_roll_trim, -cfg_.max_rocker_rad, cfg_.max_rocker_rad);
  const double bogie_l = std::clamp(bogie + bogie_roll_trim, -cfg_.max_bogie_rad, cfg_.max_bogie_rad);
  const double bogie_r = std::clamp(bogie - bogie_roll_trim, -cfg_.max_bogie_rad, cfg_.max_bogie_rad);
  out.phase = phase_;
  out.target_rad = {cfg_.axis_sign[0] * rocker_l, cfg_.axis_sign[1] * rocker_r,
                    cfg_.axis_sign[2] * bogie_l, cfg_.axis_sign[3] * bogie_r};
  return out;
}

}  // namespace umeonigiri_autonomy
