// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/linux_joystick.hpp"

#include <fcntl.h>
#include <linux/joystick.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <utility>

namespace umeonigiri_webnav {

LinuxJoystick::LinuxJoystick(std::string device) : device_(std::move(device)) {}

LinuxJoystick::~LinuxJoystick() { Close(); }

bool LinuxJoystick::Open() {
  if (fd_ >= 0) return true;
  error_.clear();
  fd_ = ::open(device_.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    error_ = std::strerror(errno);
    return false;
  }

  char name_buffer[128] = {};
  if (::ioctl(fd_, JSIOCGNAME(sizeof(name_buffer)), name_buffer) >= 0) {
    name_ = name_buffer;
  } else {
    name_ = device_;
  }

  std::uint8_t axes = 0;
  std::uint8_t buttons = 0;
  if (::ioctl(fd_, JSIOCGAXES, &axes) < 0) axes = 0;
  if (::ioctl(fd_, JSIOCGBUTTONS, &buttons) < 0) buttons = 0;
  state_ = GamepadState{};
  state_.num_axes = std::min<std::size_t>(axes, state_.axes.size());
  state_.num_buttons = std::min<std::size_t>(buttons, state_.buttons.size());
  return true;
}

void LinuxJoystick::Close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool LinuxJoystick::Poll() {
  if (fd_ < 0) return false;

  js_event event{};
  while (true) {
    const ssize_t bytes = ::read(fd_, &event, sizeof(event));
    if (bytes == static_cast<ssize_t>(sizeof(event))) {
      const std::uint8_t type = event.type & ~JS_EVENT_INIT;
      if (type == JS_EVENT_AXIS && event.number < state_.axes.size() &&
          event.number < state_.num_axes) {
        state_.axes[event.number] = event.value;
      } else if (type == JS_EVENT_BUTTON && event.number < state_.buttons.size() &&
                 event.number < state_.num_buttons) {
        state_.buttons[event.number] = event.value != 0;
      }
      continue;
    }
    if (bytes < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      return true;
    }
    // Zero bytes or a hard error means the pad was unplugged; joydev also
    // reports ENODEV on the first read after hardware removal.
    error_ = bytes == 0 ? "device closed" : std::strerror(errno);
    Close();
    return false;
  }
}

}  // namespace umeonigiri_webnav
