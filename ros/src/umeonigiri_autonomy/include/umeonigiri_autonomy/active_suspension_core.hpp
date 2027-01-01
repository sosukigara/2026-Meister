// SPDX-License-Identifier: MIT
#pragma once

#include <array>

namespace umeonigiri_autonomy {

enum class SuspensionPhase {
  kIdle,
  kManualHold,
  kFrontLift,
  kMidLift,
  kRearLift,
  kSettle,
};

struct ActiveSuspensionConfig {
  // Safety gates (fail-closed by default): no target is ever published unless both are true.
  // geometry_verified requires measured per-axis direction and link geometry (★要確認★ on real hardware).
  bool enabled{false};
  bool geometry_verified{false};
  // Per-axis polarity for [rocker_left, rocker_right, bogie_left, bogie_right].
  // Left/right servos may be mounted mirrored; values are normalized to +/-1 (★要確認★).
  std::array<double, 4> axis_sign{1.0, 1.0, 1.0, 1.0};

  // Joint limits match chassis.xacro (rocker +/-30 deg, bogie +/-35 deg).
  double max_rocker_rad{0.5236};
  double max_bogie_rad{0.6109};

  double min_forward_cmd_mps{0.10};
  double max_turn_rate_rads{0.25};
  double stall_speed_ratio{0.20};
  // Exceed 4WS fork slew time (~0.5 s) after pivot turns so normal flat-ground starts never trigger stair gait.
  double stall_trigger_sec{0.85};
  // Faster stall confirmation when IMU pitch already indicates step contact (~5.7 deg nose tilt).
  double pitch_trigger_rad{0.10};
  double pitch_stall_trigger_sec{0.30};
  double post_turn_grace_sec{0.80};
  double speed_filter_alpha{0.25};

  double front_lift_sec{0.90};
  double mid_lift_sec{0.90};
  double rear_lift_sec{0.80};
  double settle_sec{0.40};
  // Distance-based early phase advance (matches ~303.75 mm axle spacing); timer bounds remain as fallback.
  double min_phase_sec{0.25};
  double front_lift_dist_m{0.30};
  double mid_lift_dist_m{0.30};
  double rear_lift_dist_m{0.30};
  double abort_loss_sec{0.50};
  double cycle_cooldown_sec{1.50};

  // Equal-and-opposite rocker/bogie keeps bogie flat on ground while lifting front wheels ~105 mm.
  double front_lift_rocker_rad{-0.36};
  double front_lift_bogie_rad{0.36};
  double mid_lift_rocker_rad{0.16};
  double mid_lift_bogie_rad{-0.44};
  double rear_lift_rocker_rad{-0.08};
  double rear_lift_bogie_rad{0.44};

  // Independent left/right IMU roll-leveling trim for asymmetric steps and side slopes.
  double roll_level_gain{0.35};
  double roll_deadband_rad{0.035};
  double max_roll_trim_rad{0.20};
  double roll_filter_alpha{0.30};
  double roll_bogie_ratio{0.50};
};

struct ActiveSuspensionInput {
  double dt_sec{0.02};
  double cmd_vx_mps{0.0};
  double cmd_wz_rads{0.0};
  double meas_vx_mps{0.0};
  bool has_odom{false};
  double pitch_rad{0.0};
  double roll_rad{0.0};
  bool has_imu{false};
};

struct ActiveSuspensionOutput {
  SuspensionPhase phase{SuspensionPhase::kIdle};
  // [rocker_left, rocker_right, bogie_left, bogie_right] in radians.
  std::array<double, 4> target_rad{0.0, 0.0, 0.0, 0.0};
  bool should_publish{false};
};

class ActiveSuspensionCore {
 public:
  explicit ActiveSuspensionCore(const ActiveSuspensionConfig& cfg = {});

  void NotifyManualOverride(bool is_neutral_reset);
  void Reset();
  ActiveSuspensionOutput Step(const ActiveSuspensionInput& in);

  SuspensionPhase phase() const { return phase_; }
  int climb_cycles() const { return climb_cycles_; }

 private:
  ActiveSuspensionConfig cfg_;
  SuspensionPhase phase_{SuspensionPhase::kIdle};
  double phase_elapsed_sec_{0.0};
  double phase_travel_m_{0.0};
  double stall_accum_sec_{0.0};
  double abort_accum_sec_{0.0};
  double cooldown_rem_sec_{0.0};
  double turn_grace_rem_sec_{0.0};
  double filtered_vx_mps_{0.0};
  double filtered_roll_rad_{0.0};
  bool need_neutral_publish_{false};
  int climb_cycles_{0};
};

}  // namespace umeonigiri_autonomy
