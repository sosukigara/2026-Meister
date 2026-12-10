// SPDX-License-Identifier: MIT
// Pure gamepad -> teleop velocity mapping (no Linux/ROS types) so it can be tested directly.
#ifndef UMEONIGIRI_WEBNAV_GAMEPAD_MAPPING_HPP_
#define UMEONIGIRI_WEBNAV_GAMEPAD_MAPPING_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

namespace umeonigiri_webnav {

// Matches Linux joydev's fixed event payload; larger pads are truncated.
inline constexpr std::size_t kGamepadMaxAxes = 8;
inline constexpr std::size_t kGamepadMaxButtons = 16;

struct GamepadState {
  std::array<std::int16_t, kGamepadMaxAxes> axes{};
  std::array<bool, kGamepadMaxButtons> buttons{};
  std::size_t num_axes = 0;
  std::size_t num_buttons = 0;
};

struct GamepadMapping {
  // Sony DualShock 4 (054c:09cc) defaults, cross-checked against SDL2's
  // mapping string on 2026-12-10: leftx:a0, lefty:a1, rightx:a3, a:b0.
  int axis_linear = 1;
  int axis_angular = 3;
  int button_stop = 0;
  double deadzone = 0.12;
  double max_vx = 0.20;
  double max_wz = 0.60;
};

struct GamepadCommand {
  double vx = 0.0;
  double wz = 0.0;
  bool stop = false;
};

// Normalizes a raw axis to [-1, 1], suppresses the dead band, and rescales the
// remaining travel so slow stick input still starts at zero and reaches full scale.
double ApplyGamepadDeadzone(double value, double deadzone);

GamepadCommand MapGamepad(const GamepadState& state, const GamepadMapping& mapping);

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_GAMEPAD_MAPPING_HPP_
