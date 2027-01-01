// Host tests using synthetic geometry (x = +/-0.30 m, y = +/-0.25 m; front/rear steerable, mid fixed).
#include <unity.h>

#include <cmath>

#include "command.h"
#include "kinematics.h"

using meister::TwistCommand;
using meister::kin::DriveSetpoint;
using meister::kin::RobotGeometry;
using meister::kin::RockerPosition;
using meister::kin::Solve;
using meister::kin::SolveInverse;
using meister::kin::SolveStatus;
using meister::kin::SolveWithGeometry;

namespace {

constexpr uint8_t kWheels = meister::config::kNumDriveMotors;
constexpr float kFrontX = 0.30f;
constexpr float kRearX = -0.30f;
constexpr float kTrackY = 0.25f;

RobotGeometry SyntheticGeometry() {
  RobotGeometry geo;
  geo.wheel_radius = meister::config::kWheelRadius;
  const float xs[6] = {kFrontX, kFrontX, 0.0f, 0.0f, kRearX, kRearX};
  const float ys[6] = {kTrackY, -kTrackY, kTrackY, -kTrackY, kTrackY, -kTrackY};
  const bool steerable[6] = {true, true, false, false, true, true};
  const uint8_t group[6] = {0, 0, 0, 0, 1, 1};
  for (uint8_t i = 0; i < kWheels; ++i) {
    geo.wheels[i].x = xs[i];
    geo.wheels[i].y = ys[i];
    geo.wheels[i].steerable = steerable[i];
    geo.wheels[i].rocker_group = group[i];
  }
  return geo;
}

constexpr size_t kMaxRows = 2;

RockerPosition* MakeTable(const int16_t* front, const int16_t* rear,
                          const char** names, size_t count) {
  static RockerPosition table[kMaxRows];
  const size_t n = count <= kMaxRows ? count : kMaxRows;
  for (size_t i = 0; i < n; ++i) {
    table[i] = RockerPosition{};
    table[i].servo_angle[0] = front[i];
    table[i].servo_angle[1] = rear[i];
    table[i].name = names[i];
  }
  return table;
}

}  // namespace

void setUp() {}
void tearDown() {}

void test_straight_gives_equal_speeds_and_zero_steer() {
  const int16_t front[2] = {0, 0};
  const int16_t rear[2] = {0, 0};
  const char* names[2] = {"straight", "turn"};
  RockerPosition* table = MakeTable(front, rear, names, 2);

  TwistCommand t;
  t.vx = static_cast<int16_t>(meister::config::kMaxLinearMmPerSec);
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, 2, &out, true));
  TEST_ASSERT_EQUAL_INT8(0, out.rocker_row);
  const int16_t first = out.wheel_velocity[0];
  for (uint8_t i = 0; i < kWheels; ++i) {
    TEST_ASSERT_EQUAL_INT16(first, out.wheel_velocity[i]);
    TEST_ASSERT_EQUAL_INT16(0, out.wheel_steering[i]);
  }
  TEST_ASSERT_EQUAL_INT16(1000, first);
}

void test_reverse_straight_flips_steering_and_negates_speed() {
  const int16_t front[1] = {0};
  const int16_t rear[1] = {0};
  const char* names[1] = {"straight"};
  RockerPosition* table = MakeTable(front, rear, names, 1);

  TwistCommand t;
  t.vx = -static_cast<int16_t>(meister::config::kMaxLinearMmPerSec);
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, 1, &out, true));
  TEST_ASSERT_EQUAL_INT8(0, out.rocker_row);
  for (uint8_t i = 0; i < kWheels; ++i) {
    TEST_ASSERT_EQUAL_INT16(-1000, out.wheel_velocity[i]);
    TEST_ASSERT_EQUAL_INT16(0, out.wheel_steering[i]);
  }
}

void test_straight_prefers_first_row() {
  const int16_t front[2] = {0, 0};
  const int16_t rear[2] = {0, 30};
  const char* names[2] = {"straight", "turn"};
  RockerPosition* table = MakeTable(front, rear, names, 2);

  TwistCommand t;
  t.vx = 500;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, 2, &out, true));
  TEST_ASSERT_EQUAL_INT8(0, out.rocker_row);
  TEST_ASSERT_EQUAL_INT16(0, out.rocker_angle[1]);
}

void test_fixed_steer_wheels_project_onto_their_heading() {
  const int16_t front[2] = {0, 0};
  const int16_t rear[2] = {0, 0};
  const char* names[2] = {"straight", "turn"};
  RockerPosition* table = MakeTable(front, rear, names, 2);

  TwistCommand t;
  t.vx = 800;  // mm/s
  t.wz = 0;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, 2, &out, true));
  TEST_ASSERT_EQUAL_INT16(out.wheel_velocity[0], out.wheel_velocity[2]);
  TEST_ASSERT_EQUAL_INT16(out.wheel_velocity[0], out.wheel_velocity[3]);
}

void test_pure_spin_solves_via_steering_flip_and_opposing_speeds() {
  const int16_t front[1] = {0};
  const int16_t rear[1] = {0};
  const char* names[1] = {"straight"};
  RockerPosition* table = MakeTable(front, rear, names, 1);

  TwistCommand t;
  t.vx = 0;
  t.wz = 500;  // +50 deg/s CCW
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, 1, &out, true));
  // Left wheels (0, 2, 4) run backward while right wheels (1, 3, 5) run forward.
  TEST_ASSERT_TRUE(out.wheel_velocity[0] < 0);
  TEST_ASSERT_TRUE(out.wheel_velocity[1] > 0);
  TEST_ASSERT_TRUE(out.wheel_velocity[2] < 0);
  TEST_ASSERT_TRUE(out.wheel_velocity[3] > 0);
  for (uint8_t i = 0; i < kWheels; ++i) {
    TEST_ASSERT_TRUE(out.wheel_steering[i] >= meister::config::kMinSteering);
    TEST_ASSERT_TRUE(out.wheel_steering[i] <= meister::config::kMaxSteering);
  }
}

void test_combined_turn_and_straight_is_solvable_without_rocker() {
  const int16_t front[2] = {0, 0};
  const int16_t rear[2] = {0, 0};
  const char* names[2] = {"straight", "rocker"};
  RockerPosition* table = MakeTable(front, rear, names, 2);

  TwistCommand t;
  t.vx = 120;
  t.wz = 150;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, 2, &out, true));
  TEST_ASSERT_EQUAL_INT8(0, out.rocker_row);
  for (uint8_t i = 0; i < kWheels; ++i) {
    TEST_ASSERT_TRUE(out.wheel_steering[i] >= meister::config::kMinSteering);
    TEST_ASSERT_TRUE(out.wheel_steering[i] <= meister::config::kMaxSteering);
  }
}

void test_turn_splits_inner_and_outer_speed() {
  const int16_t front[2] = {0, 60};
  const int16_t rear[2] = {0, -60};
  const char* names[2] = {"none", "rocker_60"};
  RockerPosition* table = MakeTable(front, rear, names, 2);

  TwistCommand t;
  t.vx = 120;
  t.wz = 150;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, 2, &out, true));
  TEST_ASSERT_TRUE(out.wheel_velocity[0] != out.wheel_velocity[1]);
  TEST_ASSERT_TRUE(out.wheel_velocity[4] != out.wheel_velocity[5]);
}

void test_velocity_saturation_scales_uniformly() {
  const int16_t front[1] = {0};
  const int16_t rear[1] = {0};
  const char* names[1] = {"straight"};
  RockerPosition* table = MakeTable(front, rear, names, 1);

  TwistCommand t;
  t.vx = 600;
  t.wz = 600;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, 1, &out, true));
  // Outer wheel hits 1000 while inner wheel stays strictly below 1000 (ratio preserved).
  TEST_ASSERT_EQUAL_INT16(1000, out.wheel_velocity[1]);
  TEST_ASSERT_TRUE(out.wheel_velocity[0] < 1000);
}

void test_all_fixed_wheels_still_project_velocity() {
  const int16_t front[2] = {0, 0};
  const int16_t rear[2] = {0, 0};
  const char* names[2] = {"straight", "turn"};
  RockerPosition* table = MakeTable(front, rear, names, 2);
  RobotGeometry geo = SyntheticGeometry();
  for (uint8_t i = 0; i < kWheels; ++i) {
    geo.wheels[i].steerable = false;
  }

  TwistCommand t;
  t.vx = 0;
  t.wz = 1000;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, geo, table, 2, &out, true));
  TEST_ASSERT_EQUAL_INT8(0, out.rocker_row);
  TEST_ASSERT_TRUE(out.wheel_velocity[0] < 0);
  TEST_ASSERT_TRUE(out.wheel_velocity[1] > 0);
}

void test_lateral_rejected_before_geometry_gate() {
  const char* names[1] = {"straight"};
  const int16_t front[1] = {0};
  const int16_t rear[1] = {0};
  RockerPosition* table = MakeTable(front, rear, names, 1);
  TwistCommand t;
  t.vy = 1;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kLateralUnsupported,
                    Solve(t, SyntheticGeometry(), table, 1, &out));
  TEST_ASSERT_EQUAL_INT8(-1, out.rocker_row);
}

void test_production_gate_blocks_even_with_geometry() {
  const char* names[1] = {"straight"};
  const int16_t front[1] = {0};
  const int16_t rear[1] = {0};
  RockerPosition* table = MakeTable(front, rear, names, 1);
  TwistCommand t;
  t.vx = 100;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kGeometryNotFilled,
                    SolveWithGeometry(t, SyntheticGeometry(), table, 1, &out, false));
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    Solve(t, SyntheticGeometry(), table, 1, &out));
}

void test_inverse_round_trips_straight_and_turn() {
  const char* names[1] = {"straight"};
  const int16_t front[1] = {0};
  const int16_t rear[1] = {0};
  RockerPosition* table = MakeTable(front, rear, names, 1);
  const RobotGeometry geo = SyntheticGeometry();

  TwistCommand in;
  in.vx = 150;
  in.wz = 0;
  DriveSetpoint sp;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(in, geo, table, 1, &sp, true));

  TwistCommand back;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    meister::kin::SolveInverseWithGeometry(
                        sp.wheel_velocity, sp.wheel_steering, kWheels, geo, &back, true));
  TEST_ASSERT_INT_WITHIN(15, in.vx, back.vx);
  TEST_ASSERT_INT_WITHIN(20, in.wz, back.wz);
  TEST_ASSERT_EQUAL_INT16(0, back.vy);

  // Also verify combined straight + turn round-trip.
  in.vx = 120;
  in.wz = 150;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(in, geo, table, 1, &sp, true));
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    meister::kin::SolveInverseWithGeometry(
                        sp.wheel_velocity, sp.wheel_steering, kWheels, geo, &back, true));
  TEST_ASSERT_INT_WITHIN(15, in.vx, back.vx);
  TEST_ASSERT_INT_WITHIN(25, in.wz, back.wz);
}

void test_inverse_returns_no_solution_when_degenerate() {
  RobotGeometry geo = SyntheticGeometry();
  for (uint8_t i = 0; i < kWheels; ++i) {
    geo.wheels[i].x = 0.0f;
    geo.wheels[i].y = 0.0f;
  }
  int16_t vel[kWheels] = {};
  int16_t steer[kWheels] = {};
  TwistCommand out;
  TEST_ASSERT_EQUAL(SolveStatus::kNoSolution,
                    meister::kin::SolveInverseWithGeometry(vel, steer, kWheels, geo,
                                                          &out, true));
}

void test_inverse_rejects_wrong_wheel_count() {
  const RobotGeometry geo = SyntheticGeometry();
  int16_t vel[kWheels] = {};
  int16_t steer[kWheels] = {};
  TwistCommand out;
  TEST_ASSERT_EQUAL(SolveStatus::kNoSolution,
                    meister::kin::SolveInverseWithGeometry(vel, steer, kWheels - 1,
                                                          geo, &out, true));
}

void test_steering_exactly_at_limit_is_accepted() {
  RobotGeometry geo;
  geo.wheel_radius = meister::config::kWheelRadius;
  for (uint8_t i = 0; i < kWheels; ++i) {
    geo.wheels[i] = meister::kin::WheelGeometry{};
    geo.wheels[i].x = 0.0f;
    geo.wheels[i].y = 0.0f;
    geo.wheels[i].steerable = false;
    geo.wheels[i].rocker_group = 0;
  }
  geo.wheels[0].x = 1.0f;
  geo.wheels[0].steerable = true;

  const char* names[1] = {"straight"};
  const int16_t front[1] = {0};
  const int16_t rear[1] = {0};
  RockerPosition* table = MakeTable(front, rear, names, 1);

  TwistCommand t;
  t.vx = 0;
  t.wz = 500;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, geo, table, 1, &out, true));
  TEST_ASSERT_EQUAL_INT16(meister::config::kMaxSteering, out.wheel_steering[0]);
}

void test_nan_geometry_returns_no_solution() {
  RobotGeometry geo = SyntheticGeometry();
  geo.wheels[0].x = NAN;
  const char* names[1] = {"straight"};
  const int16_t front[1] = {0};
  const int16_t rear[1] = {0};
  RockerPosition* table = MakeTable(front, rear, names, 1);

  TwistCommand t;
  t.vx = 100;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kNoSolution,
                    SolveWithGeometry(t, geo, table, 1, &out, true));

  int16_t vel[kWheels] = {};
  int16_t steer[kWheels] = {};
  TwistCommand inv;
  TEST_ASSERT_EQUAL(SolveStatus::kNoSolution,
                    meister::kin::SolveInverseWithGeometry(vel, steer, kWheels, geo, &inv, true));
}

void test_full_stop_uses_first_row_and_zero_speed() {
  const int16_t front[2] = {0, 0};
  const int16_t rear[2] = {0, 0};
  const char* names[2] = {"straight", "turn"};
  RockerPosition* table = MakeTable(front, rear, names, 2);

  TwistCommand t;
  t.vx = 0;
  t.vy = 0;
  t.wz = 0;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, 2, &out, true));
  TEST_ASSERT_EQUAL_INT8(0, out.rocker_row);
  for (uint8_t i = 0; i < kWheels; ++i) {
    TEST_ASSERT_EQUAL_INT16(0, out.wheel_velocity[i]);
  }
}

void test_empty_table_returns_no_solution() {
  TwistCommand t;
  t.vx = 500;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kNoSolution,
                    SolveWithGeometry(t, SyntheticGeometry(), nullptr, 0, &out, true));
  TEST_ASSERT_EQUAL_INT8(-1, out.rocker_row);
}

void test_inverse_degenerate_when_all_wheels_collinear_at_origin() {
  RobotGeometry geo = SyntheticGeometry();
  for (uint8_t i = 0; i < kWheels; ++i) {
    geo.wheels[i].x = 0.0f;
    geo.wheels[i].y = 0.0f;
  }
  int16_t vel[kWheels] = {100, 100, 100, 100, 100, 100};
  int16_t steer[kWheels] = {0, 0, 0, 0, 0, 0};
  TwistCommand out;
  TEST_ASSERT_EQUAL(SolveStatus::kNoSolution,
                    meister::kin::SolveInverseWithGeometry(vel, steer, kWheels, geo,
                                                          &out, true));
  TEST_ASSERT_EQUAL_INT16(0, out.vx);
}

void test_huge_finite_geometry_does_not_overflow_to_ub() {
  RobotGeometry geo = SyntheticGeometry();
  geo.wheels[0].x = 1.0e35f;
  geo.wheels[0].y = 1.0e35f;
  const char* names[1] = {"straight"};
  const int16_t front[1] = {0};
  const int16_t rear[1] = {0};
  RockerPosition* table = MakeTable(front, rear, names, 1);

  TwistCommand t;
  t.vx = 0;
  t.wz = 1000;
  DriveSetpoint out;
  const SolveStatus st = SolveWithGeometry(t, geo, table, 1, &out, true);
  TEST_ASSERT_TRUE(st == SolveStatus::kNoSolution || st == SolveStatus::kOk);
  if (st == SolveStatus::kOk) {
    for (uint8_t i = 0; i < kWheels; ++i) {
      TEST_ASSERT_TRUE(out.wheel_velocity[i] >= meister::config::kMinVelocity &&
                       out.wheel_velocity[i] <= meister::config::kMaxVelocity);
      TEST_ASSERT_TRUE(out.wheel_steering[i] >= meister::config::kMinSteering &&
                       out.wheel_steering[i] <= meister::config::kMaxSteering);
    }
  }
}

void test_clamp_command_clamps_rocker_along_with_everything_else() {
  meister::RobotCommand c;
  c.base.vx = meister::TwistCommand::kMaxValue + 100;
  c.wheels[0].velocity = 5000;
  c.wheels[0].steering = -5000;
  c.wheels[0].steerable = false;
  c.rocker.angle[0] = 5000;
  c.rocker.angle[1] = -5000;
  c.rocker.angle[2] = 700;
  c.rocker.angle[3] = -700;
  c.arm.yaw = 9999;
  c.arm.shoulder_pitch = -10;
  c.arm.elbow = 5000;
  c.arm.wrist = -1;
  c.arm.gripper = 5000;
  c.arm.valid = true;

  const meister::RobotCommand out = meister::ClampCommand(c);
  TEST_ASSERT_EQUAL_INT16(meister::TwistCommand::kMaxValue, out.base.vx);
  TEST_ASSERT_EQUAL_INT16(meister::config::kMaxVelocity, out.wheels[0].velocity);
  TEST_ASSERT_EQUAL_INT16(meister::config::kMinSteering, out.wheels[0].steering);
  TEST_ASSERT_FALSE(out.wheels[0].steerable);
  TEST_ASSERT_EQUAL_INT16(meister::config::kMaxRocker, out.rocker.angle[0]);
  TEST_ASSERT_EQUAL_INT16(meister::config::kMinRocker, out.rocker.angle[1]);
  TEST_ASSERT_EQUAL_INT16(meister::config::kMaxRocker, out.rocker.angle[2]);
  TEST_ASSERT_EQUAL_INT16(meister::config::kMinRocker, out.rocker.angle[3]);
  TEST_ASSERT_EQUAL_INT16(meister::config::kMaxJoint, out.arm.yaw);
  TEST_ASSERT_EQUAL_INT16(meister::config::kMinShoulder, out.arm.shoulder_pitch);
  TEST_ASSERT_EQUAL_INT16(meister::config::kMaxJoint, out.arm.elbow);
  TEST_ASSERT_EQUAL_INT16(meister::config::kMinJoint, out.arm.wrist);
  TEST_ASSERT_EQUAL_INT16(meister::config::kMaxGripper, out.arm.gripper);
  TEST_ASSERT_TRUE(out.arm.valid);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_straight_gives_equal_speeds_and_zero_steer);
  RUN_TEST(test_reverse_straight_flips_steering_and_negates_speed);
  RUN_TEST(test_straight_prefers_first_row);
  RUN_TEST(test_fixed_steer_wheels_project_onto_their_heading);
  RUN_TEST(test_pure_spin_solves_via_steering_flip_and_opposing_speeds);
  RUN_TEST(test_combined_turn_and_straight_is_solvable_without_rocker);
  RUN_TEST(test_turn_splits_inner_and_outer_speed);
  RUN_TEST(test_velocity_saturation_scales_uniformly);
  RUN_TEST(test_all_fixed_wheels_still_project_velocity);
  RUN_TEST(test_lateral_rejected_before_geometry_gate);
  RUN_TEST(test_production_gate_blocks_even_with_geometry);
  RUN_TEST(test_inverse_round_trips_straight_and_turn);
  RUN_TEST(test_inverse_returns_no_solution_when_degenerate);
  RUN_TEST(test_inverse_rejects_wrong_wheel_count);
  RUN_TEST(test_steering_exactly_at_limit_is_accepted);
  RUN_TEST(test_nan_geometry_returns_no_solution);
  RUN_TEST(test_full_stop_uses_first_row_and_zero_speed);
  RUN_TEST(test_empty_table_returns_no_solution);
  RUN_TEST(test_inverse_degenerate_when_all_wheels_collinear_at_origin);
  RUN_TEST(test_huge_finite_geometry_does_not_overflow_to_ub);
  RUN_TEST(test_clamp_command_clamps_rocker_along_with_everything_else);
  return UNITY_END();
}
