// SPDX-License-Identifier: MIT
// Non-blocking Linux joystick (joydev) reader, kept separate from the worker thread.
#ifndef UMEONIGIRI_WEBNAV_LINUX_JOYSTICK_HPP_
#define UMEONIGIRI_WEBNAV_LINUX_JOYSTICK_HPP_

#include <string>

#include "umeonigiri_webnav/gamepad_mapping.hpp"

namespace umeonigiri_webnav {

class LinuxJoystick {
 public:
  explicit LinuxJoystick(std::string device);
  ~LinuxJoystick();

  LinuxJoystick(const LinuxJoystick&) = delete;
  LinuxJoystick& operator=(const LinuxJoystick&) = delete;

  // Returns false and sets error() when the device cannot be opened.
  bool Open();
  void Close();
  bool IsOpen() const { return fd_ >= 0; }

  const std::string& device() const { return device_; }
  const std::string& name() const { return name_; }
  const std::string& error() const { return error_; }
  const GamepadState& state() const { return state_; }

  // Drains pending js_event records. Returns false when the device disconnected.
  bool Poll();

 private:
  std::string device_;
  std::string name_;
  std::string error_;
  int fd_ = -1;
  GamepadState state_;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_LINUX_JOYSTICK_HPP_
