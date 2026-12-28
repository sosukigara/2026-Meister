// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <cmath>

#include "umeonigiri_webnav/arm_manual.hpp"

namespace umeonigiri_webnav {
namespace {

using umeonigiri_grasp::ArmGeometry;
using umeonigiri_grasp::forward_kinematics_4dof;
using umeonigiri_grasp::Joint4;
using umeonigiri_grasp::Vec3;

TEST(ArmManualKinematics, WorkspaceClampKeepsTargetInReach) {
  const ArmGeometry geom;
  Vec3 target{2.0, -2.0, 3.0};
  arm_manual::clamp_to_workspace(&target, geom);
  EXPECT_TRUE(arm_manual::inside_workspace(target, geom));
  const auto bounds = arm_manual::workspace_bounds(geom);
  EXPECT_LE(target[0], bounds.max_x);
  EXPECT_GE(target[1], bounds.min_y);
  EXPECT_LE(target[2], bounds.max_z);
}

TEST(ArmManualKinematics, FixedJ4IkRoundTripsForwardKinematics) {
  const ArmGeometry geom;
  const Joint4 source{0.35, 0.55, -0.45, 0.25};
  const auto fk = forward_kinematics_4dof(source, geom);
  const Vec3 target{fk.x, fk.y, fk.z};
  ASSERT_TRUE(arm_manual::inside_workspace(target, geom));
  const Joint4 reference{0.30, 0.50, -0.40, 0.20};
  const auto solved = arm_manual::solve_position_ik_fixed_j4(target, source[3], reference, geom);
  ASSERT_TRUE(solved.has_value());
  EXPECT_NEAR((*solved)[3], source[3], 1e-9);
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_GE((*solved)[i], geom.limits[i].first - 1e-6);
    EXPECT_LE((*solved)[i], geom.limits[i].second + 1e-6);
  }
  const auto out = forward_kinematics_4dof(*solved, geom);
  EXPECT_NEAR(out.x, target[0], arm_manual::kPositionToleranceM);
  EXPECT_NEAR(out.y, target[1], arm_manual::kPositionToleranceM);
  EXPECT_NEAR(out.z, target[2], arm_manual::kPositionToleranceM);
}

TEST(ArmManualKinematics, UnreachableOrOutOfLimitTargetsFail) {
  const ArmGeometry geom;
  const Joint4 reference{0.0, 0.3, 0.3, 0.0};
  const auto too_far = arm_manual::solve_position_ik_fixed_j4(
      Vec3{1.5, 0.0, 0.4}, 0.0, reference, geom);
  EXPECT_FALSE(too_far.has_value());
  EXPECT_FALSE(arm_manual::inside_workspace(Vec3{1.5, 0.0, 0.4}, geom));
  const auto j4_out = arm_manual::solve_position_ik_fixed_j4(
      Vec3{0.3, 0.0, 0.3}, 4.0, reference, geom);
  EXPECT_FALSE(j4_out.has_value());
}

TEST(ArmManualKinematics, GripperClamp) {
  EXPECT_DOUBLE_EQ(arm_manual::clamp_gripper(-1.0), 0.0);
  EXPECT_DOUBLE_EQ(arm_manual::clamp_gripper(0.5), 0.04);
  EXPECT_NEAR(arm_manual::clamp_gripper(0.02), 0.02, 1e-12);
}

}  // namespace
}  // namespace umeonigiri_webnav
