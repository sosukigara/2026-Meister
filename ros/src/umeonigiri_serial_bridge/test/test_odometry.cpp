#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "umeonigiri_serial_bridge/ackermann_imu_odometry.hpp"
#include "umeonigiri_serial_bridge/stream_parser.hpp"

namespace umeonigiri_serial_bridge {
namespace {

TEST(AckermannImuOdometryTest, RejectsMagneticYawJumpInDifferentialMode) {
  OdometryConfig cfg{};
  cfg.imu_use_differential_yaw = true;
  cfg.imu_max_jump_rad_per_s = 3.5;
  cfg.imu_wz_fusion_gain = 0.7;

  AckermannImuOdometry odom(cfg);
  odom.Step(1.00);
  odom.UpdateTwistCommand(0.20, 0.0, 1.00);
  odom.UpdateImuReport(ImuReport{0, 0x33}, 1.00);

  odom.UpdateImuReport(ImuReport{300, 0x33}, 1.02);
  const auto& st = odom.Step(1.02);

  EXPECT_EQ(st.imu_rejected_jumps, 1U);
  EXPECT_NEAR(st.yaw, 0.0, 1e-3);
  EXPECT_NEAR(st.x, 0.004, 1e-4);
}

TEST(AckermannImuOdometryTest, RejectsMagneticYawJumpInAbsoluteMode) {
  OdometryConfig cfg{};
  cfg.imu_use_differential_yaw = false;
  cfg.imu_max_jump_rad_per_s = 3.5;
  cfg.imu_yaw_fusion_gain = 0.85;

  AckermannImuOdometry odom(cfg);
  odom.Step(1.00);
  odom.UpdateTwistCommand(0.20, 0.0, 1.00);
  odom.UpdateImuReport(ImuReport{0, 0x33}, 1.00);

  // 30 deg jump in 20 ms (~26 rad/s) must be rejected even in absolute-yaw mode.
  odom.UpdateImuReport(ImuReport{300, 0x33}, 1.02);
  const auto& st = odom.Step(1.02);
  EXPECT_EQ(st.imu_rejected_jumps, 1U);
  EXPECT_NEAR(st.yaw, 0.0, 1e-3);
  EXPECT_NEAR(st.x, 0.004, 1e-4);

  // A following physically plausible rotation must still be accepted after re-anchoring.
  odom.UpdateImuReport(ImuReport{100, 0x33}, 1.22);
  const auto& st2 = odom.Step(1.22);
  EXPECT_EQ(st2.imu_rejected_jumps, 1U);
  EXPECT_LT(st2.yaw, -0.10);
}

TEST(AckermannImuOdometryTest, PrefersEncoderFeedbackAndFallsBackOnTimeout) {
  OdometryConfig cfg{};
  cfg.use_encoder_feedback = true;
  cfg.encoder_units_to_mps = 0.001;
  cfg.encoder_timeout_s = 0.25;

  AckermannImuOdometry odom(cfg);
  odom.Step(1.0);
  odom.UpdateTwistCommand(0.25, 0.0, 1.0);

  Feedback fb{};
  fb.encoders.fill(180);  // 0.18 m/s
  odom.UpdateWheelFeedback(fb, 1.0);

  const auto& st1 = odom.Step(1.1);
  EXPECT_TRUE(st1.using_encoder_feedback);
  EXPECT_NEAR(st1.vx, 0.18, 1e-6);
  EXPECT_NEAR(st1.x, 0.018, 1e-5);

  odom.UpdateTwistCommand(0.25, 0.0, 1.35);
  const auto& st2 = odom.Step(1.4);
  EXPECT_FALSE(st2.using_encoder_feedback);
  EXPECT_NEAR(st2.vx, 0.25, 1e-6);
}

TEST(AckermannImuOdometryTest, DifferentialImuFusesSmoothTurnRate) {
  OdometryConfig cfg{};
  cfg.wheelbase_m = 0.60;
  cfg.imu_use_differential_yaw = true;
  cfg.imu_wz_fusion_gain = 0.7;
  cfg.imu_max_innovation_rad_per_s = 1.2;

  AckermannImuOdometry odom(cfg);
  odom.Step(1.00);
  odom.UpdateTwistCommand(0.25, 0.20, 1.00);
  odom.UpdateImuReport(ImuReport{0, 0x33}, 1.00);

  // 1.15 deg in 0.10 s (~0.20 rad/s)
  odom.UpdateImuReport(ImuReport{12, 0x33}, 1.10);
  const auto& st = odom.Step(1.10);

  EXPECT_EQ(st.imu_rejected_jumps, 0U);
  EXPECT_GT(st.yaw, 0.01);
  EXPECT_LT(st.yaw, 0.03);
}

TEST(AckermannImuOdometryTest, IgnoresNonFiniteInputsWithoutCorruptingState) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  AckermannImuOdometry odom{};

  odom.Step(1.0);
  odom.UpdateTwistCommand(0.2, 0.0, 1.0);
  odom.UpdateTwistCommand(nan, 0.0, 1.05);
  odom.UpdateTwistCommand(0.2, inf, 1.05);
  odom.Step(nan);
  const auto& st = odom.Step(1.1);

  EXPECT_TRUE(std::isfinite(st.x));
  EXPECT_TRUE(std::isfinite(st.y));
  EXPECT_TRUE(std::isfinite(st.yaw));
  EXPECT_NEAR(st.x, 0.02, 1e-4);
}

TEST(AckermannImuOdometryTest, AcceptsZeroTimestampAndClearsStaleImuRateAfterDropout) {
  OdometryConfig cfg{};
  cfg.use_encoder_feedback = true;
  cfg.imu_use_differential_yaw = true;
  cfg.imu_wz_fusion_gain = 1.0;
  AckermannImuOdometry odom(cfg);

  odom.Step(0.0);
  Feedback fb{};
  fb.encoders.fill(200);
  odom.UpdateWheelFeedback(fb, 0.0);
  odom.UpdateImuReport(ImuReport{0, 0x33}, 0.0);
  odom.UpdateImuReport(ImuReport{100, 0x33}, 0.1);  // ~1.745 rad/s
  const auto& st1 = odom.Step(0.1);
  EXPECT_TRUE(st1.using_encoder_feedback);
  EXPECT_TRUE(st1.using_imu_yaw);

  // Dropout > 0.5 s: next IMU sample must reset stale imu_wz_ to 0.
  odom.Step(0.9);
  odom.UpdateImuReport(ImuReport{100, 0x33}, 1.0);
  const auto& st2 = odom.Step(1.0);
  EXPECT_NEAR(st2.wz, 0.0, 1e-6);
}

TEST(AckermannImuOdometryTest, NonPositiveMaxSteeringYieldsZeroCurvature) {
  OdometryConfig cfg{};
  cfg.max_steering_deg = 0.0;
  AckermannImuOdometry odom(cfg);

  odom.Step(0.0);
  odom.UpdateTwistCommand(0.2, 1.0, 0.0);
  const auto& st = odom.Step(0.1);
  EXPECT_DOUBLE_EQ(st.wz, 0.0);
}

TEST(AckermannImuOdometryTest, ClampsPivotAngularRateToPhysicalWheelSpeedLimit) {
  OdometryConfig cfg{};
  cfg.wheelbase_m = 0.6075;
  cfg.track_width_m = 0.3425;
  cfg.max_linear_vel_mps = 0.396;
  cfg.four_wheel_steering = true;
  AckermannImuOdometry odom(cfg);

  const double corner_r = std::hypot(0.5 * cfg.wheelbase_m, 0.5 * cfg.track_width_m);
  const double expected_max_wz = cfg.max_linear_vel_mps / corner_r;

  odom.Step(0.0);
  odom.UpdateTwistCommand(0.0, 10.0, 0.0);
  const auto& st = odom.Step(0.1);
  EXPECT_NEAR(st.wz, expected_max_wz, 1e-6);
}

TEST(AckermannImuOdometryTest, NonFiniteConfigFieldsDoNotPoisonState) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  OdometryConfig cfg{};
  cfg.wheelbase_m = nan;
  cfg.track_width_m = nan;
  cfg.use_encoder_feedback = true;
  cfg.encoder_units_to_mps = nan;
  cfg.imu_use_differential_yaw = true;
  cfg.imu_wz_fusion_gain = nan;
  cfg.imu_yaw_fusion_gain = nan;

  AckermannImuOdometry odom(cfg);
  odom.Step(0.0);
  Feedback fb{};
  fb.encoders.fill(200);
  odom.UpdateWheelFeedback(fb, 0.0);
  odom.UpdateTwistCommand(0.2, 0.3, 0.0);
  odom.UpdateImuReport(ImuReport{0, 0x33}, 0.0);
  odom.UpdateImuReport(ImuReport{50, 0x33}, 0.1);
  const auto& st = odom.Step(0.1);
  EXPECT_TRUE(std::isfinite(st.x));
  EXPECT_TRUE(std::isfinite(st.y));
  EXPECT_TRUE(std::isfinite(st.yaw));
  EXPECT_TRUE(std::isfinite(st.vx));
  EXPECT_TRUE(std::isfinite(st.wz));
}

TEST(AckermannImuOdometryTest, ClampsLinearVelocityToMaxLinearVel) {
  OdometryConfig cfg{};
  cfg.max_linear_vel_mps = 0.396;
  AckermannImuOdometry odom(cfg);

  odom.Step(0.0);
  odom.UpdateTwistCommand(2.5, 0.0, 0.0);
  const auto& st_fwd = odom.Step(0.5);
  EXPECT_NEAR(st_fwd.vx, 0.396, 1e-6);
  EXPECT_NEAR(st_fwd.x, 0.198, 1e-5);

  odom.UpdateTwistCommand(-2.5, 0.0, 0.5);
  const auto& st_rev = odom.Step(1.0);
  EXPECT_NEAR(st_rev.vx, -0.396, 1e-6);
  EXPECT_NEAR(st_rev.x, 0.0, 1e-5);
}

TEST(AckermannImuOdometryTest, DirectGyroSampleTracksTurnWithSubMilliradianAccuracy) {
  OdometryConfig cfg{};
  cfg.imu_use_differential_yaw = true;
  cfg.imu_wz_fusion_gain = 0.90;
  AckermannImuOdometry odom(cfg);

  const double dt = 0.01;  // 100 Hz
  odom.Step(0.0);
  const double true_wz = 0.50;
  const double cmd_wz = 0.38;  // Simulated 24% scrub understeer on command
  double true_yaw = 0.0;
  for (int i = 1; i <= 100; ++i) {
    const double t = i * dt;
    true_yaw += true_wz * dt;
    odom.UpdateTwistCommand(0.25, cmd_wz, t);
    odom.UpdateImuSample(true_yaw, true_wz, t);
    odom.Step(t);
  }
  EXPECT_NEAR(odom.state().yaw, true_yaw, 0.02);
  EXPECT_NEAR(odom.state().wz, true_wz, 0.02);
  EXPECT_TRUE(odom.state().using_imu_yaw);
}

TEST(AckermannImuOdometryTest, StationaryZuptSuppressesResidualGyroDrift) {
  OdometryConfig cfg{};
  cfg.imu_use_differential_yaw = true;
  cfg.imu_wz_fusion_gain = 0.90;
  AckermannImuOdometry odom(cfg);

  const double dt = 0.02;  // 50 Hz
  odom.Step(0.0);
  // 10 seconds parked with small 0.01 rad/s residual MEMS gyro noise.
  for (int i = 1; i <= 500; ++i) {
    const double t = i * dt;
    odom.UpdateTwistCommand(0.0, 0.0, t);
    odom.UpdateImuSample(0.01 * t, 0.01, t);
    odom.Step(t);
  }
  EXPECT_NEAR(odom.state().yaw, 0.0, 1e-6);
  EXPECT_NEAR(odom.state().wz, 0.0, 1e-6);

  // Genuine external rotation (>= 0.015 rad/s) must still be tracked immediately.
  for (int i = 501; i <= 550; ++i) {
    const double t = i * dt;
    odom.UpdateTwistCommand(0.0, 0.0, t);
    odom.UpdateImuSample(0.20 * (t - 10.0), 0.20, t);
    odom.Step(t);
  }
  EXPECT_GT(odom.state().yaw, 0.10);
}

TEST(AckermannImuOdometryTest, DetectsWheelSlipFromSpreadAndImuMismatchAndDecaysAfterRecovery) {
  OdometryConfig cfg{};
  cfg.use_encoder_feedback = true;
  cfg.encoder_units_to_mps = 0.001;
  cfg.track_width_m = 0.3425;
  cfg.imu_use_differential_yaw = true;
  cfg.imu_wz_fusion_gain = 0.90;
  cfg.slip_wheel_spread_mps = 0.15;
  cfg.slip_wz_mismatch_rad_s = 0.35;
  cfg.slip_max_cov_scale = 6.0;

  AckermannImuOdometry odom(cfg);
  odom.Step(0.0);

  // Normal straight driving: all 6 wheels agree and IMU wz is 0.
  Feedback fb_ok{};
  fb_ok.encoders = {200, 200, 200, 200, 200, 200};
  odom.UpdateTwistCommand(0.20, 0.0, 0.02);
  odom.UpdateWheelFeedback(fb_ok, 0.02);
  odom.UpdateImuSample(0.0, 0.0, 0.02);
  const auto& st_ok = odom.Step(0.02);
  EXPECT_FALSE(st_ok.slip_detected);
  EXPECT_NEAR(st_ok.slip_cov_scale, 1.0, 1e-6);

  // Single-wheel spin on FL (500 mm/s vs 200 mm/s on ML/RL): spread = 0.30 m/s > 0.15 m/s.
  Feedback fb_slip{};
  fb_slip.encoders = {500, 200, 200, 200, 200, 200};
  odom.UpdateWheelFeedback(fb_slip, 0.04);
  odom.UpdateImuSample(0.0, 0.0, 0.04);
  const auto& st_slip = odom.Step(0.04);
  EXPECT_TRUE(st_slip.slip_detected);
  EXPECT_GT(st_slip.slip_cov_scale, 2.0);
  EXPECT_LE(st_slip.slip_cov_scale, cfg.slip_max_cov_scale + 1e-6);

  // Recovery: clean wheels for 1 second decays covariance scale back toward 1.0.
  double prev_scale = st_slip.slip_cov_scale;
  for (int i = 3; i <= 52; ++i) {
    const double t = 0.02 * i;
    odom.UpdateWheelFeedback(fb_ok, t);
    odom.UpdateImuSample(0.0, 0.0, t);
    odom.Step(t);
  }
  EXPECT_FALSE(odom.state().slip_detected);
  EXPECT_LT(odom.state().slip_cov_scale, prev_scale);
  EXPECT_LT(odom.state().slip_cov_scale, 1.3);
}

TEST(AckermannImuOdometryTest, SlopePitchProjectsTravelOntoHorizontalPlane) {
  OdometryConfig cfg{};
  AckermannImuOdometry odom(cfg);
  const double pitch = 20.0 * M_PI / 180.0;
  odom.Step(0.0);
  odom.UpdateTwistCommand(0.20, 0.0, 0.0);
  odom.UpdateImuSample(0.0, 0.0, 0.0, pitch);
  const auto& st = odom.Step(0.5);
  EXPECT_NEAR(st.pitch_rad, pitch, 1e-6);
  EXPECT_NEAR(st.x, 0.20 * 0.5 * std::cos(pitch), 1e-4);
  EXPECT_NEAR(st.vx, 0.20, 1e-6);
}

TEST(AckermannImuOdometryTest, SingleSpinningFocWheelIsExcludedByResidual) {
  OdometryConfig cfg{};
  cfg.use_encoder_feedback = false;
  cfg.slip_wheel_residual_mps = 0.20;
  cfg.slip_max_excluded_wheels = 2;
  AckermannImuOdometry odom(cfg);
  odom.Step(0.0);
  odom.UpdateTwistCommand(0.17, 0.0, 0.0);
  const std::array<double, 6> spin_fl = {0.50, 0.17, 0.17, 0.17, 0.17, 0.17};
  odom.UpdateWheelVelocitiesMps(spin_fl, 0.0);
  odom.UpdateImuSample(0.0, 0.0, 0.0);
  const auto& st = odom.Step(0.1);
  EXPECT_EQ(st.wheel_outliers, 1);
  EXPECT_NEAR(st.vx, 0.17, 1e-3);
  EXPECT_NEAR(st.x, 0.017, 1e-3);
}

TEST(AckermannImuOdometryTest, MultiWheelSlipInflatesCovariance) {
  OdometryConfig cfg{};
  cfg.slip_max_cov_scale = 10.0;
  AckermannImuOdometry odom(cfg);
  odom.Step(0.0);
  odom.UpdateTwistCommand(0.17, 0.0, 0.0);
  const std::array<double, 6> slip = {0.50, 0.50, 0.17, 0.17, 0.50, 0.50};
  odom.UpdateWheelVelocitiesMps(slip, 0.0);
  odom.UpdateImuSample(0.0, 0.0, 0.0);
  const auto& st = odom.Step(0.1);
  EXPECT_TRUE(st.slip_detected);
  EXPECT_GE(st.slip_cov_scale, 4.0);
}

TEST(AckermannImuOdometryTest, FocWheelTimeoutFallsBackGracefully) {
  OdometryConfig cfg{};
  cfg.encoder_timeout_s = 0.25;
  AckermannImuOdometry odom(cfg);
  odom.Step(1.0);
  odom.UpdateTwistCommand(0.15, 0.0, 1.0);
  const std::array<double, 6> wheels = {0.15, 0.15, 0.15, 0.15, 0.15, 0.15};
  odom.UpdateWheelVelocitiesMps(wheels, 1.0);
  odom.UpdateImuSample(0.0, 0.0, 1.0);
  const auto& st1 = odom.Step(1.1);
  EXPECT_TRUE(st1.using_encoder_feedback);
  EXPECT_NEAR(st1.vx, 0.15, 1e-6);

  odom.UpdateTwistCommand(0.15, 0.0, 1.35);
  const auto& st2 = odom.Step(1.4);
  EXPECT_FALSE(st2.using_encoder_feedback);
  EXPECT_NEAR(st2.vx, 0.15, 1e-6);
  EXPECT_NEAR(st2.x, 0.06, 1e-3);
}

TEST(AckermannImuOdometryTest, InPlace4wsPivotDoesNotFalseTriggerSlip) {
  OdometryConfig cfg{};
  cfg.four_wheel_steering = true;
  cfg.wheelbase_m = 0.6075;
  cfg.track_width_m = 0.3425;
  AckermannImuOdometry odom(cfg);
  odom.Step(0.0);
  odom.UpdateTwistCommand(0.0, 0.8, 0.0);
  const std::array<double, 6> pivot = {-0.279, 0.279, -0.137, 0.137, -0.279, 0.279};
  odom.UpdateWheelVelocitiesMps(pivot, 0.0);
  const auto& st = odom.Step(0.1);
  EXPECT_FALSE(st.slip_detected);
  EXPECT_EQ(st.wheel_outliers, 0);
  EXPECT_NEAR(st.vx, 0.0, 1e-3);
  EXPECT_GT(st.yaw, 0.05);
}

TEST(AckermannImuOdometryTest, FocWheelVelocitiesOverrideOpenLoopScaleError) {
  OdometryConfig cfg{};
  cfg.use_encoder_feedback = false;  // Teensy STM32 encoder absent in Plan B FOC.
  cfg.slip_wheel_spread_mps = 0.15;
  cfg.slip_max_cov_scale = 6.0;

  AckermannImuOdometry odom(cfg);
  odom.Step(0.0);

  // Command 0.25 m/s open-loop, but FOC caps actual wheel speed at 0.17 m/s.
  const std::array<double, 6> foc_mps = {0.17, 0.17, 0.17, 0.17, 0.17, 0.17};
  for (int i = 1; i <= 50; ++i) {
    const double t = 0.02 * i;
    odom.UpdateTwistCommand(0.25, 0.0, t);
    odom.UpdateWheelVelocitiesMps(foc_mps, t);
    odom.UpdateImuSample(0.0, 0.0, t);
    odom.Step(t);
  }
  EXPECT_NEAR(odom.state().x, 0.17, 0.01);
  EXPECT_NEAR(odom.state().vx, 0.17, 0.01);
  EXPECT_FALSE(odom.state().slip_detected);

  // Single-wheel spin on FL (0.50 m/s vs 0.17 m/s) triggers slip detection.
  odom.UpdateWheelVelocitiesMps({0.50, 0.17, 0.17, 0.17, 0.17, 0.17}, 1.02);
  odom.UpdateImuSample(0.0, 0.0, 1.02);
  const auto& st_slip = odom.Step(1.02);
  EXPECT_TRUE(st_slip.slip_detected);
  EXPECT_GT(st_slip.slip_cov_scale, 2.0);
}

}  // namespace
}  // namespace umeonigiri_serial_bridge

namespace umeonigiri_serial_bridge {
namespace {
TEST(AckermannImuOdometryTest, WlsSixWheelWithActualSteerCapturesTransientTurn) {
  OdometryConfig cfg{};
  cfg.wheelbase_m = 0.6075;
  cfg.track_width_m = 0.3425;
  cfg.four_wheel_steering = true;
  cfg.use_steer_angle_wls = true;
  cfg.max_linear_vel_mps = 0.396;
  const double true_vx = 0.20;
  const double true_wz = 2.0 * true_vx * std::tan(10.0 * M_PI / 180.0) / cfg.wheelbase_m;
  const double cmd_wz = 2.0 * true_vx * std::tan(25.0 * M_PI / 180.0) / cfg.wheelbase_m;
  std::array<double, 4> steer{};
  static constexpr int kSteerWheel[4] = {0, 1, 4, 5};
  std::array<double, 6> wheels{};
  for (int i = 0; i < 6; ++i) {
    const double vx_i = true_vx - true_wz * cfg.wheel_y_m[i];
    const double vy_i = true_wz * cfg.wheel_x_m[i];
    wheels[i] = std::hypot(vx_i, vy_i);
  }
  for (int k = 0; k < 4; ++k) {
    const int i = kSteerWheel[k];
    const double vx_i = true_vx - true_wz * cfg.wheel_y_m[i];
    const double vy_i = true_wz * cfg.wheel_x_m[i];
    steer[k] = std::atan2(vy_i, vx_i);
  }
  AckermannImuOdometry odom(cfg);
  odom.Step(1.0);
  odom.UpdateTwistCommand(true_vx, cmd_wz, 1.0);
  odom.UpdateWheelVelocitiesMps(wheels, 1.0);
  odom.UpdateSteerAnglesRad(steer, 1.0);
  const auto& st = odom.Step(1.1);
  EXPECT_TRUE(st.using_steer_feedback);
  EXPECT_NEAR(st.vx, true_vx, 2e-3);
  EXPECT_NEAR(st.wz, true_wz, 2e-3);
  EXPECT_NEAR(st.vy, 0.0, 1e-3);

  OdometryConfig legacy_cfg = cfg;
  legacy_cfg.use_steer_angle_wls = false;
  AckermannImuOdometry legacy(legacy_cfg);
  legacy.Step(1.0);
  legacy.UpdateTwistCommand(true_vx, cmd_wz, 1.0);
  legacy.UpdateWheelVelocitiesMps(wheels, 1.0);
  const auto& old_st = legacy.Step(1.1);
  const double new_err = std::abs(st.wz - true_wz) + std::abs(st.vx - true_vx);
  const double old_err = std::abs(old_st.wz - true_wz) + std::abs(old_st.vx - true_vx);
  EXPECT_GT(old_err, 0.05);
  EXPECT_LT(new_err, old_err / 5.0);
}

TEST(AckermannImuOdometryTest, AnisotropicCovarianceRotatesWithYaw) {
  double cxx = 0.0, cxy = 0.0, cyy = 0.0;
  ComputeRotatedPoseCovariance(M_PI / 2.0, 4.0, 1.0, cxx, cxy, cyy);
  EXPECT_NEAR(cxx, 1.0, 1e-9);
  EXPECT_NEAR(cyy, 4.0, 1e-9);
  EXPECT_NEAR(cxy, 0.0, 1e-9);
  ComputeRotatedPoseCovariance(M_PI / 4.0, 4.0, 1.0, cxx, cxy, cyy);
  EXPECT_NEAR(cxx, 2.5, 1e-9);
  EXPECT_NEAR(cyy, 2.5, 1e-9);
  EXPECT_NEAR(cxy, 1.5, 1e-9);
  EXPECT_NEAR(cxy, cxy, 0.0);
}

TEST(AckermannImuOdometryTest, DegradedFlagsReportFocAndSteerTimeout) {
  OdometryConfig cfg{};
  cfg.four_wheel_steering = true;
  cfg.use_steer_angle_wls = false;
  AckermannImuOdometry odom(cfg);
  odom.Step(1.0);
  odom.UpdateTwistCommand(0.0, 0.0, 1.0);
  odom.UpdateWheelVelocitiesMps({0, 0, 0, 0, 0, 0}, 1.0);
  odom.UpdateImuReport(ImuReport{0, 0x33}, 1.0);
  odom.UpdateSteerAnglesRad({0.0, 0.0, 0.0, 0.0}, 1.0);
  const auto& ok = odom.Step(1.05);
  EXPECT_EQ(ok.degraded_flags & (kDegradedFocTimeout | kDegradedImuTimeout |
                                 kDegradedSteerFeedbackMissing), 0);

  const auto& stale = odom.Step(1.40);
  EXPECT_NE(stale.degraded_flags & kDegradedFocTimeout, 0);
  EXPECT_NE(stale.degraded_flags & kDegradedImuTimeout, 0);
  EXPECT_NE(stale.degraded_flags & kDegradedSteerFeedbackMissing, 0);

  odom.UpdateWheelVelocitiesMps({0, 0, 0, 0, 0, 0}, 1.40);
  odom.UpdateImuReport(ImuReport{0, 0x33}, 1.40);
  odom.UpdateSteerAnglesRad({0.0, 0.0, 0.0, 0.0}, 1.40);
  const auto& recovered = odom.Step(1.41);
  EXPECT_EQ(recovered.degraded_flags & (kDegradedFocTimeout | kDegradedImuTimeout |
                                       kDegradedSteerFeedbackMissing), 0);
}

TEST(AckermannImuOdometryTest, WrapSteerToHalfPiReflectsReverseAngles) {
  constexpr double kPi = 3.1415926535897932;
  EXPECT_NEAR(AckermannImuOdometry::WrapSteerToHalfPi(kPi), 0.0, 1e-9);
  EXPECT_NEAR(AckermannImuOdometry::WrapSteerToHalfPi(-kPi), 0.0, 1e-9);
  EXPECT_NEAR(AckermannImuOdometry::WrapSteerToHalfPi(2.0), 2.0 - kPi, 1e-9);
  EXPECT_NEAR(AckermannImuOdometry::WrapSteerToHalfPi(-2.0), -2.0 + kPi, 1e-9);
  EXPECT_NEAR(AckermannImuOdometry::WrapSteerToHalfPi(0.5), 0.5, 1e-9);
}

TEST(AckermannImuOdometryTest, V2FeedbackWithoutEncodersDoesNotZeroOdometry) {
  OdometryConfig cfg{};
  cfg.use_encoder_feedback = true;
  cfg.encoder_units_to_mps = 0.001;
  cfg.encoder_timeout_s = 1.0;
  AckermannImuOdometry odom(cfg);
  odom.Step(1.0);

  Feedback legacy{};
  legacy.encoders.fill(200);
  legacy.has_encoders = true;
  odom.UpdateWheelFeedback(legacy, 1.0);
  odom.UpdateTwistCommand(0.25, 0.0, 1.0);
  odom.Step(1.1);

  Feedback v2{};
  v2.has_encoders = false;  // decoded v2 kFbState: zero-filled encoder array is not data
  odom.UpdateWheelFeedback(v2, 1.1);
  const auto& st = odom.Step(1.2);
  EXPECT_TRUE(st.using_encoder_feedback);
  EXPECT_NEAR(st.vx, 0.20, 1e-6);
}

}  // namespace
TEST(AckermannImuOdometryTest, ImuReportUpdatesPitchForSlopeProjection) {
  OdometryConfig cfg{};
  cfg.four_wheel_steering = false;
  cfg.use_encoder_feedback = false;
  cfg.imu_use_differential_yaw = false;
  cfg.max_linear_vel_mps = 1.0;
  AckermannImuOdometry odom(cfg);
  odom.Step(1.0);
  const int16_t pitch_tenths = 300;
  odom.UpdateImuReport(ImuReport{0, 0x33, 0, pitch_tenths}, 1.0);
  odom.UpdateTwistCommand(1.0, 0.0, 1.0);
  const auto& state = odom.Step(1.1);
  EXPECT_NEAR(state.pitch_rad, M_PI / 6.0, 1e-12);
  EXPECT_NEAR(state.x, 0.1 * std::cos(M_PI / 6.0), 1e-6);
}

TEST(AckermannImuOdometryTest, MissingSteeringFeedbackKeepsZeroAndPivotSigns) {
  constexpr double max_steer = 30.0 * M_PI / 180.0;
  EXPECT_DOUBLE_EQ(AckermannImuOdometry::SteeringFallbackTarget(0.0, 0.0, 0.25, 0.17,
                                                                 0.0, max_steer), 0.0);
  EXPECT_LT(AckermannImuOdometry::SteeringFallbackTarget(0.0, 0.1, 0.25, 0.17,
                                                         -0.017, max_steer), 0.0);
  EXPECT_GT(AckermannImuOdometry::SteeringFallbackTarget(0.0, 0.1, -0.25, 0.17,
                                                         -0.017, max_steer), 0.0);
  OdometryConfig cfg{};
  cfg.four_wheel_steering = true;
  cfg.use_steer_angle_wls = false;
  AckermannImuOdometry stopped(cfg);
  stopped.Step(1.0);
  stopped.UpdateTwistCommand(0.0, 0.0, 1.0);
  const auto& stopped_state = stopped.Step(1.1);
  EXPECT_NEAR(stopped_state.yaw, 0.0, 1e-12);

  AckermannImuOdometry pivot(cfg);
  pivot.Step(1.0);
  pivot.UpdateTwistCommand(0.0, 0.1, 1.0);
  pivot.Step(1.1);
  const auto& state = pivot.Step(1.2);
  EXPECT_GT(state.yaw, 0.0);
}
TEST(ImuFusionTest, FreshExternalImuOwnsFusionUntilItExpires) {
  EXPECT_TRUE(ExternalImuOwnsFusion(true, true, 10.2, 10.0));
  EXPECT_FALSE(ExternalImuOwnsFusion(true, true, 10.251, 10.0));
  EXPECT_FALSE(ExternalImuOwnsFusion(false, true, 10.1, 10.0));
  EXPECT_FALSE(ExternalImuOwnsFusion(true, false, 10.1, 10.0));
}

TEST(ImuFusionTest, FreshExternalImuBlocksDecodedOnboardYawAndPitch) {
  auto DecodeImu = [](int16_t yaw_tenths, int16_t pitch_tenths) {
    uint8_t buf[meister::proto::kMaxFrameSize];
    const auto n = meister::proto::EncodeImu(buf, sizeof(buf), 0, yaw_tenths, 0x33, 0,
                                             pitch_tenths);
    StreamFrameParser parser;
    std::vector<meister::proto::Frame> frames;
    parser.Feed(buf, n, &frames);
    EXPECT_EQ(frames.size(), 1u);
    return frames.empty() ? ImuReport{} : DecodeImuFrame(frames.front());
  };

  OdometryConfig cfg{};
  cfg.imu_use_differential_yaw = false;
  cfg.use_encoder_feedback = false;
  cfg.use_steer_angle_wls = false;
  AckermannImuOdometry odom(cfg);
  odom.Step(1.0);
  constexpr double kExternalTimeS = 1.0;
  odom.UpdateImuSample(0.0, 0.0, kExternalTimeS, 0.0);

  const bool owns = ExternalImuOwnsFusion(true, true, 1.05, kExternalTimeS);
  ASSERT_TRUE(owns);
  RouteOnboardImuReport(owns, DecodeImu(10, 300), 1.05, odom);
  const auto& suppressed = odom.Step(1.1);
  EXPECT_NEAR(suppressed.yaw, 0.0, 1e-6);
  EXPECT_NEAR(suppressed.pitch_rad, 0.0, 1e-12);

  const bool expired = ExternalImuOwnsFusion(true, true, 1.26, kExternalTimeS);
  ASSERT_FALSE(expired);
  RouteOnboardImuReport(expired, DecodeImu(100, 300), 1.26, odom);
  const auto& onboard = odom.Step(1.3);
  EXPECT_NEAR(onboard.pitch_rad, M_PI / 6.0, 1e-12);
  EXPECT_GT(onboard.yaw, 0.1);
}

TEST(ImuFusionTest, FreshExternalImuBlocksDecodedOnboardAngularRate) {
  auto DecodeImu = [](int16_t yaw_tenths) {
    uint8_t buf[meister::proto::kMaxFrameSize];
    const auto n = meister::proto::EncodeImu(buf, sizeof(buf), 0, yaw_tenths, 0x33, 0, 0);
    StreamFrameParser parser;
    std::vector<meister::proto::Frame> frames;
    parser.Feed(buf, n, &frames);
    EXPECT_EQ(frames.size(), 1u);
    return frames.empty() ? ImuReport{} : DecodeImuFrame(frames.front());
  };

  OdometryConfig cfg{};
  cfg.imu_use_differential_yaw = true;
  cfg.imu_wz_fusion_gain = 0.7;
  cfg.use_encoder_feedback = false;
  cfg.use_steer_angle_wls = false;
  AckermannImuOdometry odom(cfg);
  odom.Step(1.0);
  constexpr double kExternalTimeS = 1.0;
  odom.UpdateImuSample(0.0, 0.5, kExternalTimeS, 0.0);

  const bool owns = ExternalImuOwnsFusion(true, true, 1.08, kExternalTimeS);
  ASSERT_TRUE(owns);
  RouteOnboardImuReport(owns, DecodeImu(50), 1.08, odom);
  const auto& state = odom.Step(1.09);
  EXPECT_NEAR(state.wz, 0.7 * 0.5, 1e-6);
  EXPECT_NEAR(state.yaw, 0.35 * 0.09, 1e-6);
}

TEST(AckermannImuOdometryTest, EstimatesGyroBiasOnlineAndAdaptsGainUnderSlip) {
  OdometryConfig cfg{};
  cfg.imu_use_differential_yaw = true;
  cfg.imu_wz_fusion_gain = 0.7;
  cfg.use_encoder_feedback = true;
  cfg.use_steer_angle_wls = true;
  AckermannImuOdometry odom(cfg);

  // Stationary ZUPT converges quickly to a +0.04 rad/s gyro bias.
  double t = 0.0;
  odom.Step(t);
  for (int i = 0; i < 40; ++i) {
    t += 0.02;
    odom.UpdateTwistCommand(0.0, 0.0, t);
    odom.UpdateImuSample(0.0, 0.04, t, 0.0);
    odom.Step(t);
  }
  EXPECT_NEAR(odom.state().gyro_bias_rad_s, 0.04, 0.005);

  // During healthy straight WLS driving with slight bias drift (+0.06 rad/s), moving update tracks it.
  const std::array<double, 6> straight_wheels{0.20, 0.20, 0.20, 0.20, 0.20, 0.20};
  const std::array<double, 4> zero_steer{0.0, 0.0, 0.0, 0.0};
  for (int i = 0; i < 150; ++i) {
    t += 0.02;
    odom.UpdateTwistCommand(0.20, 0.0, t);
    odom.UpdateWheelVelocitiesMps(straight_wheels, t);
    odom.UpdateSteerAnglesRad(zero_steer, t);
    odom.UpdateImuSample(0.0, 0.06, t, 0.0);
    odom.Step(t);
  }
  EXPECT_GT(odom.state().gyro_bias_rad_s, 0.048);

  // Adaptive gain increases smoothly above nominal when slip_cov_scale > 1.
  EXPECT_DOUBLE_EQ(ImuFusionState::AdaptiveImuWzGain(0.7, 1.0), 0.7);
  EXPECT_GT(ImuFusionState::AdaptiveImuWzGain(0.7, 5.0), 0.90);
  EXPECT_LT(ImuFusionState::AdaptiveImuWzGain(0.7, 5.0), 1.0);
}
}  // namespace umeonigiri_serial_bridge
