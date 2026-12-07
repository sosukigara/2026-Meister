// SPDX-License-Identifier: MIT
#include "umeonigiri_autonomy/active_suspension_core.hpp"

#include <algorithm>
#include <cmath>

namespace umeonigiri_autonomy {

ActiveSuspensionCore::ActiveSuspensionCore(const ActiveSuspensionConfig& cfg)
    : cfg_(cfg) {}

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
}

ActiveSuspensionOutput ActiveSuspensionCore::Step(const ActiveSuspensionInput& in) {
  ActiveSuspensionOutput out;
  const double dt = std::max(0.0, in.dt_sec);

  if (phase_ == SuspensionPhase::kManualHold) {
    out.phase = phase_;
    out.should_publish = false;
    return out;
  }

  if (in.has_odom && std::isfinite(in.meas_vx_mps)) {
    const double a = std::clamp(cfg_.speed_filter_alpha, 0.01, 1.0);
    filtered_vx_mps_ = (1.0 - a) * filtered_vx_mps_ + a * in.meas_vx_mps;
  }

  const bool forward_driving =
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
    phase_elapsed_sec_ += dt;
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
  out.phase = phase_;
  out.target_rad = {rocker, rocker, bogie, bogie};
  return out;
}

}  // namespace umeonigiri_autonomy
