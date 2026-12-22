// SPDX-License-Identifier: MIT
#pragma once

#include <cstddef>
#include <limits>
#include <vector>

#include "umeonigiri_autonomy/shortest_smooth_planner_core.hpp"

namespace umeonigiri_autonomy {

struct TrackerConfig {
  // Physical geometry injected from meister_robot.yaml / ROS params (R2 single source).
  double wheelbase_m{0.6075};
  double max_linear_vel{0.50};
  double min_linear_vel{0.08};
  double max_angular_vel{1.40};
  double max_linear_accel{0.90};
  double max_linear_decel{1.10};
  double max_angular_accel{2.40};
  // Centripetal acceleration cap for non-stop cornering speed profile.
  double max_lateral_accel{0.45};
  // Lateral stiffness and heading feedback gain (k_y sets min convergence length, k_theta [1/s]).
  double k_y{12.0};
  double k_theta{4.2};
  // Integral cross-track gain [1/(m*s)] cancels steady-state lateral bias (slope, trim, odom drift).
  double k_i_lat{0.55};
  // Anti-windup cap on integral approach heading [rad].
  double max_lat_integral_rad{0.18};
  // Damping ratio (>= 0.90) keeps corner convergence crisp without limit-cycle weaving.
  double damping_ratio{1.00};
  // Smith-predictor pose-lead and curvature-preview horizon [s] compensating smoother + actuator lag.
  double actuator_lag_s{0.08};
  // Optional extra curvature preview [m] for hardware steering lag.
  double curvature_lookahead_m{0.0};
  // Optional minimum turning radius [m] (0 = unconstrained, >0 enforces |wz| <= vx / R_min).
  double min_turning_radius_m{0.0};
  // STS3235 steering rate limit (default 2.2 rad/s loaded estimate; ★要確認★ hardware measurement).
  double max_steer_rate_rad_s{2.2};
  double steer_align_tolerance_rad{0.10};
  double steer_align_timeout_s{0.6};
  double steer_time_constant_s{0.04};  // ★要確認★ STS3235 first-order steering lag
  bool enable_bidirectional_terminal{false};
  double terminal_max_reverse_m{0.15};
  // Allow zero-radius in-place pivot turns at start/goal even when min_turning_radius_m > 0
  // (e.g. counter-phase 6W 4WS that has finite R_min while driving but pivots at vx == 0).
  bool allow_in_place_rotation_with_min_radius{false};
  // Only rotate in place when starting facing away from the path (> enter_rad).
  double start_rotate_enter_rad{1.15};
  double start_rotate_exit_rad{0.10};
  double start_rotate_vel{1.00};
  // Distance from goal to begin final deceleration and stop.
  double goal_xy_tolerance{0.12};
  // Final heading tolerance [rad]; >= pi disables final in-place yaw alignment.
  double goal_yaw_tolerance{3.15};
};

struct TrackerCommand {
  double vx{0.0};
  double wz{0.0};
  double cross_track_error_m{0.0};
  double heading_error_rad{0.0};
  double remaining_dist_m{0.0};
  bool rotating_to_start{false};
  bool rotating_to_goal{false};
  bool goal_reached{false};
};

class ExactPathTrackerCore {
 public:
  explicit ExactPathTrackerCore(const TrackerConfig& cfg = TrackerConfig{});

  void SetConfig(const TrackerConfig& cfg);
  const TrackerConfig& Config() const { return cfg_; }

  void SetPath(const std::vector<Point2D>& path,
               double goal_yaw = std::numeric_limits<double>::quiet_NaN());
  void Reset();
  // Synchronize internal command history when the ROS plugin scales or aborts the output command.
  void OverrideLastCommand(double vx, double wz);
  void OnControlAborted();
  /// Feed measured mean steering angle [rad] (NaN clears -> model fallback).
  void SetSteerAngleMeasurementRad(double delta_rad);

  TrackerCommand ComputeVelocity(
      const Pose2D& robot_pose,
      double dt_s,
      double meas_vx = std::numeric_limits<double>::quiet_NaN(),
      double meas_wz = std::numeric_limits<double>::quiet_NaN());

 private:
  struct PathSample {
    double x{0.0};
    double y{0.0};
    double s{0.0};
    double yaw{0.0};
    double curvature{0.0};
    double dk_ds{0.0};
    double v_ref{0.0};
    // Precomputed segment geometry from sample i to i+1 for O(1) hot-loop projection.
    double dx{0.0};
    double dy{0.0};
    double inv_l2{0.0};
    double seg_len{0.0};
    double inv_seg_len{0.0};
    double dyaw{0.0};
  };

  struct CommandRecord {
    double dt{0.0};
    double vx{0.0};
    double wz{0.0};
  };

  void RebuildVelocityProfile();
  void ProjectPose(const Pose2D& p, std::size_t hint, bool allow_local_window,
                   std::size_t& best_seg, double& best_t, double& best_d2) const;
  bool TryGoalYawAlignment(const Pose2D& robot_pose, bool in_goal_xy, bool check_goal_yaw,
                           double dt, double meas_vx, double meas_wz, TrackerCommand& cmd);
  void ComputeTerminalApproach(double dt, double goal_dist, const Pose2D& robot_pose,
                               double meas_vx, double meas_wz, bool allow_in_place_rotate,
                               double& target_vx, double& target_wz, bool& in_place_pivot);
  void SlewAndClampCommand(double dt, bool in_place_pivot, double target_vx, double target_wz,
                           TrackerCommand& cmd);
  void UpdateSteerState(double dt);
  bool SteeringAlignHold(double dt, double target_vx, double target_wz);
  double SampleYawNear(std::size_t hint_seg, double s_query) const;
  double SampleCurvatureNear(std::size_t hint_seg, double s_query) const;
  double SampleDkDsNear(std::size_t hint_seg, double s_query) const;
  void RecordCommand(double dt, double vx, double wz);
  Pose2D PredictPoseWithLag(const Pose2D& robot_pose, double lag_s,
                            double meas_vx, double meas_wz) const;

  TrackerConfig cfg_;
  std::vector<PathSample> samples_;
  std::vector<double> curvature_scratch_;
  std::size_t last_seg_idx_{0};
  bool has_pose_progress_{false};
  double last_proj_x_{0.0};
  double last_proj_y_{0.0};
  bool rotating_to_start_{false};
  bool rotating_to_goal_{false};
  double goal_yaw_{0.0};
  double prev_vx_{0.0};
  double prev_wz_{0.0};
  double steer_meas_rad_{0.0};
  bool steer_meas_valid_{false};
  double steer_state_rad_{0.0};
  bool steer_dynamics_active_{false};
  bool steer_aligning_{false};
  double steer_align_timer_s_{0.0};
  double lat_integral_{0.0};
  // Fixed-size ring buffer of recent commands for Smith-predictor lag compensation.
  static constexpr std::size_t kCmdHistoryCap = 16;
  CommandRecord cmd_history_[kCmdHistoryCap]{};
  std::size_t cmd_hist_head_{0};
  std::size_t cmd_hist_count_{0};
};

}  // namespace umeonigiri_autonomy
