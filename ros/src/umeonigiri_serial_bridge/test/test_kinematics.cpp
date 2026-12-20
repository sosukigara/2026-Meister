#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "umeonigiri_serial_bridge/ackermann_imu_odometry.hpp"
#include "umeonigiri_serial_bridge/kinematics.hpp"

namespace msb = umeonigiri_serial_bridge;
namespace {

msb::TwistKinematics Default() {
  msb::TwistKinematics k;
  k.wheelbase_m = 0.3;
  k.max_linear_vel_mps = 1.0;
  k.max_steering_deg = 30.0;
  return k;
}

}  // namespace

TEST(TwistToActuators, StraightForward) {
  const auto cmd = msb::TwistToActuators(0.5, 0.0, Default());
  EXPECT_EQ(cmd.steering_tenths, 0);
  EXPECT_EQ(cmd.velocity_permille, 500);
}

TEST(TwistToActuators, StraightReverseDoesNotDeflectSteering) {
  const auto cmd = msb::TwistToActuators(-0.5, 0.0, Default());
  EXPECT_EQ(cmd.steering_tenths, 0);
  EXPECT_EQ(cmd.velocity_permille, -500);
}

TEST(TwistToActuators, CurvedReverseMaintainsTrueBicycleCurvature) {
  const auto k = Default();
  const auto cmd = msb::TwistToActuators(-0.5, -0.5, k);
  const int expected =
      static_cast<int>(std::nearbyint(std::atan(0.3 * 1.0) * 180.0 / M_PI * 10.0));
  EXPECT_EQ(cmd.steering_tenths, expected);
  EXPECT_EQ(cmd.velocity_permille, -500);
}

TEST(TwistToActuators, LeftTurnIsPositiveSteering) {
  const auto k = Default();
  const auto cmd = msb::TwistToActuators(0.5, 0.5, k);
  const int expected =
      static_cast<int>(std::nearbyint(std::atan2(0.3 * 0.5, 0.5) * 180.0 / M_PI * 10.0));
  EXPECT_EQ(cmd.steering_tenths, expected);
  EXPECT_GT(cmd.steering_tenths, 0);
  EXPECT_EQ(cmd.velocity_permille, 500);
}

TEST(TwistToActuators, SteeringClampsToMax) {
  const auto cmd = msb::TwistToActuators(0.1, 5.0, Default());
  EXPECT_EQ(cmd.steering_tenths, 300);
}

TEST(TwistToActuators, NearZeroVxGivesFullDeflectionNoDrive) {
  const auto k = Default();
  auto cmd = msb::TwistToActuators(0.0, 1.0, k);
  EXPECT_EQ(cmd.steering_tenths, 300);
  EXPECT_EQ(cmd.velocity_permille, 0);

  cmd = msb::TwistToActuators(0.0, -1.0, k);
  EXPECT_EQ(cmd.steering_tenths, -300);
  EXPECT_EQ(cmd.velocity_permille, 0);
}

TEST(TwistToActuators, StopIsAllZero) {
  const auto cmd = msb::TwistToActuators(0.0, 0.0, Default());
  EXPECT_EQ(cmd.steering_tenths, 0);
  EXPECT_EQ(cmd.velocity_permille, 0);
}

TEST(TwistToActuators, VelocityClamps) {
  auto k = Default();
  EXPECT_EQ(msb::TwistToActuators(2.0, 0.0, k).velocity_permille, 1000);
  EXPECT_EQ(msb::TwistToActuators(-2.0, 0.0, k).velocity_permille, -1000);
}

TEST(TwistToActuators, InvertFlags) {
  auto k = Default();
  k.drive_invert = true;
  EXPECT_EQ(msb::TwistToActuators(0.5, 0.0, k).velocity_permille, -500);

  k = Default();
  k.steer_invert = true;
  const int expected =
      static_cast<int>(std::nearbyint(std::atan2(0.3, 1.0) * 180.0 / M_PI * 10.0));
  EXPECT_EQ(msb::TwistToActuators(0.5, 0.5, k).steering_tenths, -expected);
}

TEST(TwistToActuators, RejectsNonPositiveLimits) {
  auto k = Default();
  k.max_linear_vel_mps = 0.0;
  EXPECT_THROW(msb::TwistToActuators(0.1, 0.0, k), std::invalid_argument);

  k = Default();
  k.max_steering_deg = -1.0;
  EXPECT_THROW(msb::TwistToActuators(0.1, 0.0, k), std::invalid_argument);
}

// Half-to-even rounding must match Python round() at 0.5 boundaries.
TEST(TwistToActuators, RoundsHalfToEvenLikePythonRound) {
  auto k = Default();
  k.max_linear_vel_mps = 4.0;  // vx=0.002 -> 0.5 permille
  EXPECT_EQ(msb::TwistToActuators(0.002, 0.0, k).velocity_permille, 0);

  k.max_linear_vel_mps = 3.0;  // vx=0.005 -> 1.666... -> 2
  EXPECT_EQ(msb::TwistToActuators(0.005, 0.0, k).velocity_permille, 2);
}

TEST(AckermannImuOdometry, FusesBicycleMotionWithBno055ImuHeading) {
  msb::OdometryConfig cfg{};
  cfg.wheelbase_m = 0.30;
  cfg.max_linear_vel_mps = 2.0;
  cfg.max_steering_deg = 30.0;
  cfg.imu_yaw_fusion_gain = 0.85;
  // Isolate absolute-yaw fusion from the magnetic-jump gate (covered in test_odometry).
  cfg.imu_max_jump_rad_per_s = 100.0;
  msb::AckermannImuOdometry odom(cfg);

  odom.Step(0.0);
  odom.UpdateTwistCommand(1.0, 0.0, 0.0);
  for (int i = 1; i <= 10; ++i) {
    odom.Step(i * 0.02);
  }
  EXPECT_NEAR(odom.state().x, 0.20, 1e-4);
  EXPECT_NEAR(odom.state().y, 0.0, 1e-4);

  msb::ImuReport imu0{0, 0xFF};
  odom.UpdateImuReport(imu0, 0.20);
  msb::ImuReport imu1{300, 0xFF};
  odom.UpdateImuReport(imu1, 0.22);
  odom.Step(0.22);

  EXPECT_GT(odom.state().yaw, 0.40);
}

TEST(AckermannImuOdometry, ExactArcIntegrationMatchesAnalyticSemicircle) {
  msb::OdometryConfig cfg{};
  cfg.wheelbase_m = 0.30;
  cfg.max_linear_vel_mps = 2.0;
  cfg.max_steering_deg = 30.0;
  cfg.cmd_timeout_s = 10.0;
  msb::AckermannImuOdometry odom(cfg);

  // R = 1.0 m semicircle in two large steps (dt=0.5s, dyaw=pi/2) hits (0, 2R) with exact arc integration.
  const double vx = M_PI / 2.0;
  const double wz = M_PI / 2.0;
  odom.Step(0.0);
  odom.UpdateTwistCommand(vx, wz, 0.0);
  odom.Step(1.0);
  odom.UpdateTwistCommand(vx, wz, 1.0);
  odom.Step(2.0);

  EXPECT_NEAR(odom.state().x, 0.0, 1e-9);
  EXPECT_NEAR(odom.state().y, 2.0, 1e-9);
}

TEST(AckermannImuOdometry, WrapAngleNormalizesToMinusPiToPi) {
  EXPECT_NEAR(msb::AckermannImuOdometry::WrapAngle(0.0), 0.0, 1e-12);
  EXPECT_NEAR(msb::AckermannImuOdometry::WrapAngle(3.0 * M_PI / 2.0), -M_PI / 2.0, 1e-12);
  EXPECT_NEAR(msb::AckermannImuOdometry::WrapAngle(-3.0 * M_PI / 2.0), M_PI / 2.0, 1e-12);
  EXPECT_NEAR(msb::AckermannImuOdometry::WrapAngle(5.0 * M_PI / 4.0), -3.0 * M_PI / 4.0, 1e-12);
}

TEST(TwistToSixWheelActuators, LeftTurnCounterSteersWithAckermannAndDifferentialSpeed) {
  msb::TwistKinematics k;
  k.wheelbase_m = 0.60;
  k.track_width_m = 0.50;
  k.max_linear_vel_mps = 0.28;
  k.max_steering_deg = 30.0;
  k.use_4ws_ackermann = true;

  const auto sw = msb::TwistToSixWheelActuators(0.20, 0.20, k);
  EXPECT_GT(sw.steering_tenths[0], 0);
  EXPECT_GT(sw.steering_tenths[1], 0);
  EXPECT_EQ(sw.steering_tenths[2], 0);
  EXPECT_EQ(sw.steering_tenths[3], 0);
  EXPECT_LT(sw.steering_tenths[4], 0);
  EXPECT_LT(sw.steering_tenths[5], 0);
  EXPECT_GT(sw.steering_tenths[0], sw.steering_tenths[1]);
  EXPECT_GT(sw.velocity_permille[1], sw.velocity_permille[0]);
  EXPECT_GT(sw.velocity_permille[3], sw.velocity_permille[2]);
  EXPECT_GT(sw.velocity_permille[5], sw.velocity_permille[4]);
}

TEST(TwistToSixWheelActuators, ScalesAllSixWheelsProportionallyWhenOuterWheelSaturates) {
  msb::TwistKinematics k;
  k.wheelbase_m = 0.60;
  k.track_width_m = 0.50;
  k.max_linear_vel_mps = 0.25;
  k.max_steering_deg = 30.0;
  k.use_4ws_ackermann = true;

  const auto sw = msb::TwistToSixWheelActuators(0.25, 0.25, k);
  EXPECT_EQ(sw.velocity_permille[1], 1000);
  EXPECT_LT(sw.velocity_permille[0], 700);
}

TEST(TwistToSixWheelActuators, InPlacePivotTurnSteersTangentAndCounterRotatesLeftRight) {
  msb::TwistKinematics k;
  k.wheelbase_m = 0.60;
  k.track_width_m = 0.50;
  k.max_linear_vel_mps = 0.50;
  k.max_steering_deg = 60.0;
  k.use_4ws_ackermann = true;

  // CCW pivot turn (vx=0, wz=+0.5 rad/s): FL & RR steer negative, FR & RL steer positive,
  // left wheels reverse, right wheels drive forward.
  const auto sw = msb::TwistToSixWheelActuators(0.0, 0.5, k);
  EXPECT_LT(sw.steering_tenths[0], 0);
  EXPECT_GT(sw.steering_tenths[1], 0);
  EXPECT_EQ(sw.steering_tenths[2], 0);
  EXPECT_EQ(sw.steering_tenths[3], 0);
  EXPECT_GT(sw.steering_tenths[4], 0);
  EXPECT_LT(sw.steering_tenths[5], 0);
  EXPECT_EQ(sw.steering_tenths[0], -sw.steering_tenths[1]);
  EXPECT_EQ(sw.steering_tenths[0], sw.steering_tenths[5]);

  EXPECT_LT(sw.velocity_permille[0], 0);
  EXPECT_GT(sw.velocity_permille[1], 0);
  EXPECT_LT(sw.velocity_permille[2], 0);
  EXPECT_GT(sw.velocity_permille[3], 0);
  EXPECT_LT(sw.velocity_permille[4], 0);
  EXPECT_GT(sw.velocity_permille[5], 0);
  EXPECT_EQ(sw.velocity_permille[0], -sw.velocity_permille[1]);
  EXPECT_EQ(sw.velocity_permille[2], -sw.velocity_permille[3]);
}

TEST(AckermannImuOdometry, IntegratesInPlacePivotTurnWhenFourWheelSteeringEnabled) {
  msb::OdometryConfig cfg{};
  cfg.wheelbase_m = 0.60;
  cfg.track_width_m = 0.50;
  cfg.four_wheel_steering = true;
  cfg.cmd_timeout_s = 2.0;
  msb::AckermannImuOdometry odom(cfg);

  odom.Step(0.0);
  odom.UpdateTwistCommand(0.0, 0.5, 0.0);
  for (int i = 1; i <= 20; ++i) {
    odom.Step(i * 0.05);
  }
  EXPECT_NEAR(odom.state().x, 0.0, 1e-6);
  EXPECT_NEAR(odom.state().y, 0.0, 1e-6);
  EXPECT_NEAR(odom.state().yaw, 0.5, 1e-3);
}

TEST(TwistToActuators, NonFiniteInputReturnsZeroCommand) {
  const auto k = Default();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  for (const auto& [vx, wz] : std::vector<std::pair<double, double>>{
           {nan, 0.0}, {0.0, nan}, {inf, 0.0}, {-inf, 0.5}, {0.2, inf}}) {
    const auto cmd = msb::TwistToActuators(vx, wz, k);
    EXPECT_EQ(cmd.steering_tenths, 0);
    EXPECT_EQ(cmd.velocity_permille, 0);

    const auto sw = msb::TwistToSixWheelActuators(vx, wz, k);
    for (int16_t s : sw.steering_tenths) EXPECT_EQ(s, 0);
    for (int16_t v : sw.velocity_permille) EXPECT_EQ(v, 0);
  }
}

TEST(TwistToActuators, ClampsExtremeInputsAndLargeSteeringLimitWithoutOverflow) {
  auto k = Default();
  k.max_steering_deg = 5000.0;
  const auto cmd = msb::TwistToActuators(1e100, 0.0, k);
  EXPECT_EQ(cmd.velocity_permille, meister::proto::kMaxVelocity);
  EXPECT_EQ(cmd.steering_tenths, 0);

  const auto steer_cmd = msb::TwistToActuators(0.1, 1e100, k);
  EXPECT_EQ(steer_cmd.steering_tenths, meister::proto::kMaxSteering);

  const auto sw = msb::TwistToSixWheelActuators(1e100, 0.0, k);
  for (int16_t v : sw.velocity_permille) {
    EXPECT_EQ(v, meister::proto::kMaxVelocity);
  }
}

TEST(TwistToActuators, RejectsNonFiniteOrNonPositiveGeometry) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto k = Default();
  k.wheelbase_m = nan;
  EXPECT_THROW(msb::TwistToActuators(0.1, 0.0, k), std::invalid_argument);
  EXPECT_THROW(msb::TwistToSixWheelActuators(0.1, 0.0, k), std::invalid_argument);

  k = Default();
  k.track_width_m = nan;
  EXPECT_THROW(msb::TwistToSixWheelActuators(0.1, 0.0, k), std::invalid_argument);

  k = Default();
  k.track_width_m = -0.1;
  EXPECT_THROW(msb::TwistToSixWheelActuators(0.1, 0.0, k), std::invalid_argument);
}
