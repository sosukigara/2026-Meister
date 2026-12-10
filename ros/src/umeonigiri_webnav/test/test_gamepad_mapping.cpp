// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <cmath>

#include "umeonigiri_webnav/gamepad_mapping.hpp"

namespace umeonigiri_webnav {
namespace {

GamepadState MakeState() {
  GamepadState state;
  state.num_axes = 6;
  state.num_buttons = 13;
  return state;
}

TEST(GamepadMapping, RestingStickCommandsZero) {
  const GamepadState state = MakeState();
  const GamepadCommand cmd = MapGamepad(state, GamepadMapping{});
  EXPECT_DOUBLE_EQ(cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(cmd.wz, 0.0);
  EXPECT_FALSE(cmd.stop);
}

TEST(GamepadMapping, LeftStickUpDrivesForward) {
  GamepadState state = MakeState();
  state.axes[1] = -32767;
  GamepadMapping mapping;
  mapping.max_vx = 0.30;
  mapping.max_wz = 0.80;

  const GamepadCommand cmd = MapGamepad(state, mapping);
  EXPECT_NEAR(cmd.vx, 0.30, 1e-9);
  EXPECT_DOUBLE_EQ(cmd.wz, 0.0);
}

TEST(GamepadMapping, RightStickRightTurnsClockwise) {
  GamepadState state = MakeState();
  state.axes[3] = 32767;
  GamepadMapping mapping;
  mapping.max_vx = 0.30;
  mapping.max_wz = 0.80;

  const GamepadCommand cmd = MapGamepad(state, mapping);
  EXPECT_DOUBLE_EQ(cmd.vx, 0.0);
  EXPECT_NEAR(cmd.wz, -0.80, 1e-9);
}

TEST(GamepadMapping, SmallAxisNoiseIsSuppressed) {
  GamepadState state = MakeState();
  state.axes[1] = -2000;  // ~0.061, inside the default 0.12 dead band.
  const GamepadCommand cmd = MapGamepad(state, GamepadMapping{});
  EXPECT_DOUBLE_EQ(cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(cmd.wz, 0.0);
}

TEST(GamepadMapping, TravelOutsideDeadzoneIsRescaled) {
  GamepadState state = MakeState();
  state.axes[1] = -16384;  // -0.5
  GamepadMapping mapping;
  mapping.deadzone = 0.20;
  mapping.max_vx = 0.20;

  const GamepadCommand cmd = MapGamepad(state, mapping);
  // int16 quantization puts the raw value at 0.500015..., so allow the tiny
  // mismatch against the ideal -0.5 input.
  EXPECT_NEAR(cmd.vx, (0.5 - 0.20) / 0.80 * 0.20, 1e-5);
}

TEST(GamepadMapping, StopButtonHeldOverridesSticks) {
  GamepadState state = MakeState();
  state.axes[1] = -32767;
  state.axes[3] = 32767;
  state.buttons[0] = true;

  const GamepadCommand cmd = MapGamepad(state, GamepadMapping{});
  EXPECT_DOUBLE_EQ(cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(cmd.wz, 0.0);
  EXPECT_TRUE(cmd.stop);
}

TEST(GamepadMapping, OutputSaturatesAtConfiguredLimit) {
  GamepadState state = MakeState();
  state.axes[3] = 32767;
  GamepadMapping mapping;
  mapping.max_wz = 1.5;

  const GamepadCommand cmd = MapGamepad(state, mapping);
  EXPECT_NEAR(cmd.wz, -1.5, 1e-9);
}

TEST(GamepadMapping, AxisIndexOutsidePayloadIsIgnored) {
  GamepadState state = MakeState();
  GamepadMapping mapping;
  mapping.axis_linear = 7;
  mapping.axis_angular = 9;

  const GamepadCommand cmd = MapGamepad(state, mapping);
  EXPECT_DOUBLE_EQ(cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(cmd.wz, 0.0);
}

TEST(GamepadMapping, DeadzoneRescaleIsContinuousAtTheBandEdge) {
  EXPECT_DOUBLE_EQ(ApplyGamepadDeadzone(0.12, 0.12), 0.0);
  EXPECT_NEAR(ApplyGamepadDeadzone(0.1201, 0.12), (0.1201 - 0.12) / 0.88, 1e-9);
  EXPECT_DOUBLE_EQ(ApplyGamepadDeadzone(-1.0, 0.12), -1.0);
  EXPECT_DOUBLE_EQ(ApplyGamepadDeadzone(1.0, 0.12), 1.0);
}

}  // namespace
}  // namespace umeonigiri_webnav
