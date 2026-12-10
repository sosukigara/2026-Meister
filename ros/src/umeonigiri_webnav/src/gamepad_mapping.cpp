// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/gamepad_mapping.hpp"

#include <algorithm>
#include <cmath>

namespace umeonigiri_webnav {
namespace {

constexpr double kRawAxisFullScale = 32767.0;

double NormalizeAxis(std::int16_t raw) {
  return std::clamp(static_cast<double>(raw) / kRawAxisFullScale, -1.0, 1.0);
}

bool HasAxis(const GamepadState& state, int index) {
  return index >= 0 && static_cast<std::size_t>(index) < state.num_axes &&
         static_cast<std::size_t>(index) < state.axes.size();
}

bool HasButton(const GamepadState& state, int index) {
  return index >= 0 && static_cast<std::size_t>(index) < state.num_buttons &&
         static_cast<std::size_t>(index) < state.buttons.size();
}

}  // namespace

double ApplyGamepadDeadzone(double value, double deadzone) {
  const double band = std::clamp(deadzone, 0.0, 0.95);
  const double magnitude = std::abs(value);
  if (magnitude <= band) {
    return 0.0;
  }
  const double rescaled = (magnitude - band) / (1.0 - band);
  return std::clamp(std::copysign(rescaled, value), -1.0, 1.0);
}

GamepadCommand MapGamepad(const GamepadState& state, const GamepadMapping& mapping) {
  GamepadCommand command;
  if (HasButton(state, mapping.button_stop) && state.buttons[mapping.button_stop]) {
    command.stop = true;
    return command;
  }

  // DualShock 4 reports stick-up as a negative raw value; ROS forward is +x and
  // counter-clockwise yaw is +z, so both stick axes are inverted.
  const double linear = HasAxis(state, mapping.axis_linear)
                            ? ApplyGamepadDeadzone(NormalizeAxis(state.axes[mapping.axis_linear]),
                                                   mapping.deadzone)
                            : 0.0;
  const double angular = HasAxis(state, mapping.axis_angular)
                             ? ApplyGamepadDeadzone(NormalizeAxis(state.axes[mapping.axis_angular]),
                                                    mapping.deadzone)
                             : 0.0;
  command.vx = -linear * std::max(0.0, mapping.max_vx);
  command.wz = -angular * std::max(0.0, mapping.max_wz);
  return command;
}

}  // namespace umeonigiri_webnav
