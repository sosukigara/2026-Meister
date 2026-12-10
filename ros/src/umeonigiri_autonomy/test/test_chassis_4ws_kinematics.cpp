// SPDX-License-Identifier: MIT
#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "umeonigiri_autonomy/chassis_4ws_kinematics.hpp"

namespace umeonigiri_autonomy {
namespace {

TEST(Chassis4wsKinematicsTest, StraightDrivingProducesZeroSteerAndEqualWheelOmegas) {
  const std::array<double, 6> zeros{};
  const auto res = ComputeChassis4wsKinematics(0.27, 0.0, 0.396, zeros, false, zeros);
  EXPECT_TRUE(res.moving);
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR(res.steer_rad[i], 0.0, 1e-9);
    EXPECT_NEAR(res.wheel_vel_mps[i], 0.27, 1e-9);
    EXPECT_NEAR(res.wheel_omega_rads[i], 0.27 / kChassisWheelRadiusM, 1e-6);
  }
}

TEST(Chassis4wsKinematicsTest, PureSpinSymmetricSteerAndUniformSpeedLimiting) {
  const std::array<double, 6> zeros{};
  const auto res = ComputeChassis4wsKinematics(0.0, 2.0, 0.396, zeros, false, zeros);
  EXPECT_TRUE(res.moving);
  // Corner steer angles must stay within [-pi/2, pi/2] and respect symmetry.
  for (std::size_t i : {0u, 1u, 4u, 5u}) {
    EXPECT_LE(std::abs(res.steer_rad[i]), kChassisMaxSteerRad + 1e-9);
  }
  EXPECT_NEAR(res.steer_rad[0], -res.steer_rad[1], 1e-9);
  EXPECT_NEAR(res.steer_rad[0], -res.steer_rad[4], 1e-9);
  EXPECT_NEAR(res.steer_rad[1], -res.steer_rad[5], 1e-9);

  // Uniform scaling caps max wheel linear velocity to max_wheel_speed_mps.
  double max_v = 0.0;
  for (double v : res.wheel_vel_mps) {
    max_v = std::max(max_v, std::abs(v));
  }
  EXPECT_NEAR(max_v, 0.396, 1e-6);
}

TEST(Chassis4wsKinematicsTest, SteerAlignmentAttenuatesWheelSpeedDuringLargeSlew) {
  const std::array<double, 6> zeros{};
  const auto aligned = ComputeChassis4wsKinematics(0.0, 0.5, 0.396, zeros, false, zeros);
  const auto slewing = ComputeChassis4wsKinematics(0.0, 0.5, 0.396, zeros, true, zeros);
  EXPECT_LT(std::abs(slewing.wheel_vel_mps[0]), std::abs(aligned.wheel_vel_mps[0]));
  EXPECT_GE(std::abs(slewing.wheel_vel_mps[0]), 0.34 * std::abs(aligned.wheel_vel_mps[0]));
}

TEST(Chassis4wsKinematicsTest, GuardsNonFiniteInputsAndJointChangeNaN) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  std::array<double, 6> bad_steer = {nan, 0.2, 0.0, 0.0, inf, -0.2};

  const auto res = ComputeChassis4wsKinematics(nan, 0.5, inf, bad_steer, true, bad_steer);
  EXPECT_FALSE(res.moving);
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_TRUE(std::isfinite(res.steer_rad[i]));
    EXPECT_DOUBLE_EQ(res.wheel_vel_mps[i], 0.0);
    EXPECT_DOUBLE_EQ(res.wheel_omega_rads[i], 0.0);
  }

  // NaN in incoming JointState must not silence future finite changes.
  std::vector<double> prev = {0.0, 1.0};
  std::vector<double> cur_nan = {nan, 1.0};
  std::vector<double> cur_moved = {0.5, 1.0};
  EXPECT_FALSE(HasJointPositionChange(cur_nan, prev));
  EXPECT_TRUE(HasJointPositionChange(cur_moved, prev));
  EXPECT_TRUE(HasJointPositionChange(cur_moved, cur_nan));
}

}  // namespace
}  // namespace umeonigiri_autonomy
