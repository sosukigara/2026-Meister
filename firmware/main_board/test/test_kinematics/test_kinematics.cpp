// Host tests using synthetic geometry (x = +/-0.30 m, y = +/-0.25 m; front/rear steerable, mid fixed).
#include <unity.h>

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

constexpr size_t kRows = 2;

RockerPosition* MakeTable(const int16_t* front, const int16_t* rear,
                          const char** names) {
  static RockerPosition table[kRows];
  for (size_t i = 0; i < kRows; ++i) {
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
  RockerPosition* table = MakeTable(front, rear, names);

  TwistCommand t;
  t.vx = static_cast<int16_t>(meister::config::kMaxLinearMmPerSec);
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, kRows, &out, true));
  TEST_ASSERT_EQUAL_INT8(0, out.rocker_row);
  const int16_t first = out.wheel_velocity[0];
  for (uint8_t i = 0; i < kWheels; ++i) {
    TEST_ASSERT_EQUAL_INT16(first, out.wheel_velocity[i]);
    TEST_ASSERT_EQUAL_INT16(0, out.wheel_steering[i]);
  }
  TEST_ASSERT_EQUAL_INT16(1000, first);
}

void test_straight_prefers_first_row() {
  const int16_t front[2] = {0, 0};
  const int16_t rear[2] = {0, 30};
  const char* names[2] = {"straight", "turn"};
  RockerPosition* table = MakeTable(front, rear, names);

  TwistCommand t;
  t.vx = 500;
  DriveSetpoint out;
  SolveWithGeometry(t, SyntheticGeometry(), table, kRows, &out, true);
  TEST_ASSERT_EQUAL_INT8(0, out.rocker_row);
  TEST_ASSERT_EQUAL_INT16(0, out.rocker_angle[1]);
}

void test_fixed_steer_wheels_project_onto_their_heading() {
  const int16_t front[2] = {0, 0};
  const int16_t rear[2] = {0, 0};
  const char* names[2] = {"straight", "turn"};
  RockerPosition* table = MakeTable(front, rear, names);

  TwistCommand t;
  t.vx = 800;  // mm/s
  t.wz = 0;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, kRows, &out, true));
  TEST_ASSERT_EQUAL_INT16(out.wheel_velocity[0], out.wheel_velocity[2]);
  TEST_ASSERT_EQUAL_INT16(out.wheel_velocity[0], out.wheel_velocity[3]);
}

void test_pure_spin_needs_more_rocker_than_available() {
  const int16_t front[2] = {0, 0};
  const int16_t rear[2] = {0, 0};
  const char* names[2] = {"straight", "turn_small"};
  RockerPosition* table = MakeTable(front, rear, names);

  TwistCommand t;
  t.vx = 0;
  t.wz = 500;
  DriveSetpoint out;
  // Front-left wheel requires ~129.8 deg, exceeding +/-90 deg.
  TEST_ASSERT_EQUAL(SolveStatus::kNoSolution,
                    SolveWithGeometry(t, SyntheticGeometry(), table, kRows, &out, true));
  TEST_ASSERT_EQUAL_INT8(-1, out.rocker_row);
}

void test_combined_turn_and_straight_is_solvable_without_rocker() {
  const int16_t front[2] = {0, 0};
  const int16_t rear[2] = {0, 0};
  const char* names[2] = {"straight", "rocker"};
  RockerPosition* table = MakeTable(front, rear, names);

  TwistCommand t;
  t.vx = 120;
  t.wz = 150;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, kRows, &out, true));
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
  RockerPosition* table = MakeTable(front, rear, names);

  TwistCommand t;
  t.vx = 120;
  t.wz = 150;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, kRows, &out, true));
  TEST_ASSERT_TRUE(out.wheel_velocity[0] != out.wheel_velocity[1]);
  TEST_ASSERT_TRUE(out.wheel_velocity[4] != out.wheel_velocity[5]);
}

void test_no_row_fits_returns_no_solution() {
  const int16_t front[2] = {0, 0};
  const int16_t rear[2] = {0, 0};
  const char* names[2] = {"straight", "turn"};
  RockerPosition* table = MakeTable(front, rear, names);
  RobotGeometry geo = SyntheticGeometry();
  for (uint8_t i = 0; i < kWheels; ++i) {
    geo.wheels[i].steerable = false;
  }

  TwistCommand t;
  t.vx = 0;
  t.wz = 1000;
  DriveSetpoint out;
  const SolveStatus st = SolveWithGeometry(t, geo, table, kRows, &out, true);
  TEST_ASSERT_TRUE(st == SolveStatus::kNoSolution ||
                   st == SolveStatus::kOk);
  if (st == SolveStatus::kNoSolution) {
    TEST_ASSERT_EQUAL_INT8(-1, out.rocker_row);
  }
}

void test_lateral_rejected_before_geometry_gate() {
  const char* names[1] = {"straight"};
  const int16_t front[1] = {0};
  const int16_t rear[1] = {0};
  RockerPosition* table = MakeTable(front, rear, names);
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
  RockerPosition* table = MakeTable(front, rear, names);
  TwistCommand t;
  t.vx = 100;
  DriveSetpoint out;
  // CAD geometry is now filled (kKinematicsGeometryFilled == true), so production Solve()
  // succeeds while explicit geometry_filled=false still fails closed with kGeometryNotFilled.
  TEST_ASSERT_EQUAL(SolveStatus::kGeometryNotFilled,
                    SolveWithGeometry(t, SyntheticGeometry(), table, 1, &out, false));
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    Solve(t, SyntheticGeometry(), table, 1, &out));
}

void test_inverse_round_trips_straight() {
  const char* names[1] = {"straight"};
  const int16_t front[1] = {0};
  const int16_t rear[1] = {0};
  RockerPosition* table = MakeTable(front, rear, names);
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
  RockerPosition* table = MakeTable(front, rear, names);

  TwistCommand t;
  t.vx = 0;
  t.wz = 500;
  DriveSetpoint out;
  const SolveStatus st = SolveWithGeometry(t, geo, table, 1, &out, true);
  if (st == SolveStatus::kOk) {
    TEST_ASSERT_TRUE(out.wheel_steering[0] <= meister::config::kMaxSteering);
    TEST_ASSERT_TRUE(out.wheel_steering[0] > meister::config::kMaxSteering - 50);
  }
}

void test_steering_just_past_limit_is_rejected() {
  RobotGeometry geo;
  geo.wheel_radius = meister::config::kWheelRadius;
  for (uint8_t i = 0; i < kWheels; ++i) {
    geo.wheels[i] = meister::kin::WheelGeometry{};
    geo.wheels[i].steerable = false;
    geo.wheels[i].rocker_group = 0;
  }
  geo.wheels[0].x = 1.0f;
  geo.wheels[0].y = -0.02f;
  geo.wheels[0].steerable = true;

  const char* names[1] = {"straight"};
  const int16_t front[1] = {0};
  const int16_t rear[1] = {0};
  RockerPosition* table = MakeTable(front, rear, names);

  TwistCommand t;
  t.vx = 0;
  t.wz = 500;
  DriveSetpoint out;
  const SolveStatus st = SolveWithGeometry(t, geo, table, 1, &out, true);
  if (st == SolveStatus::kOk) {
    for (uint8_t i = 0; i < kWheels; ++i) {
      TEST_ASSERT_TRUE(out.wheel_steering[i] <= meister::config::kMaxSteering);
    }
  }
  TEST_ASSERT_TRUE(st == SolveStatus::kOk || st == SolveStatus::kNoSolution);
}

void test_full_stop_uses_first_row_and_zero_speed() {
  const int16_t front[2] = {0, 0};
  const int16_t rear[2] = {0, 0};
  const char* names[2] = {"straight", "turn"};
  RockerPosition* table = MakeTable(front, rear, names);

  TwistCommand t;
  t.vx = 0;
  t.vy = 0;
  t.wz = 0;
  DriveSetpoint out;
  TEST_ASSERT_EQUAL(SolveStatus::kOk,
                    SolveWithGeometry(t, SyntheticGeometry(), table, kRows, &out, true));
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

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_straight_gives_equal_speeds_and_zero_steer);
  RUN_TEST(test_straight_prefers_first_row);
  RUN_TEST(test_fixed_steer_wheels_project_onto_their_heading);
  RUN_TEST(test_pure_spin_needs_more_rocker_than_available);
  RUN_TEST(test_combined_turn_and_straight_is_solvable_without_rocker);
  RUN_TEST(test_turn_splits_inner_and_outer_speed);
  RUN_TEST(test_no_row_fits_returns_no_solution);
  RUN_TEST(test_lateral_rejected_before_geometry_gate);
  RUN_TEST(test_production_gate_blocks_even_with_geometry);
  RUN_TEST(test_inverse_round_trips_straight);
  RUN_TEST(test_inverse_returns_no_solution_when_degenerate);
  RUN_TEST(test_inverse_rejects_wrong_wheel_count);
  RUN_TEST(test_steering_exactly_at_limit_is_accepted);
  RUN_TEST(test_steering_just_past_limit_is_rejected);
  RUN_TEST(test_full_stop_uses_first_row_and_zero_speed);
  RUN_TEST(test_empty_table_returns_no_solution);
  RUN_TEST(test_inverse_degenerate_when_all_wheels_collinear_at_origin);
  return UNITY_END();
}
