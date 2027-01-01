// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/gamepad_worker.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace umeonigiri_webnav {
namespace {

using Clock = std::chrono::steady_clock;

// Matches ros/config/meister_robot.yaml (339 mm/s, 12 rps FOC rated) and TeleopWorker limits.
constexpr double kGamepadMaxLinearMps = 0.339;
constexpr double kGamepadMaxAngularRadS = 1.5;

double ClampLimit(double value, double upper) {
  if (!std::isfinite(value)) return 0.0;
  return std::clamp(value, 0.0, upper);
}

}  // namespace

GamepadWorker::GamepadWorker(TeleopSink* teleop, GamepadWorkerOptions options,
                             NavSink* nav, CommandSink* command)
    : teleop_(teleop),
      nav_(nav),
      command_(command),
      options_(std::move(options)),
      device_(options_.device) {}

GamepadWorker::~GamepadWorker() { Stop(); }

void GamepadWorker::Start() {
  if (running_.exchange(true)) return;
  thread_ = std::thread([this] { Loop(); });
}

void GamepadWorker::Stop() {
  bool was_running = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    was_running = running_.exchange(false);
  }
  if (was_running) {
    stop_cv_.notify_all();
    if (thread_.joinable()) thread_.join();
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = false;
    cmd_vx_ = 0.0;
    cmd_wz_ = 0.0;
  }
  if (teleop_ != nullptr) teleop_->StopDrive();
}

nlohmann::json GamepadWorker::Status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = Clock::now();
  const bool heartbeat_fresh =
      enabled_ && (now - last_heartbeat_) <= options_.heartbeat_timeout;
  nlohmann::json axes = state_.axes;
  nlohmann::json buttons = state_.buttons;
  return nlohmann::json{
      {"available", true},
      {"connected", connected_},
      {"enabled", heartbeat_fresh},
      {"device", device_},
      {"name", name_},
      {"error", error_},
      {"axes", std::move(axes)},
      {"buttons", std::move(buttons)},
      {"num_axes", state_.num_axes},
      {"num_buttons", state_.num_buttons},
      {"stop", stop_held_},
      {"cmd", {{"vx", cmd_vx_}, {"wz", cmd_wz_}}},
      {"mapping",
       {{"axis_linear", options_.mapping.axis_linear},
        {"axis_angular", options_.mapping.axis_angular},
        {"button_stop", options_.mapping.button_stop},
        {"deadzone", options_.mapping.deadzone},
        {"max_vx", options_.mapping.max_vx},
        {"max_wz", options_.mapping.max_wz}}},
      {"heartbeat_ms",
       last_heartbeat_ == Clock::time_point{}
           ? -1
           : std::max<std::int64_t>(
                 0, std::chrono::duration_cast<std::chrono::milliseconds>(now - last_heartbeat_)
                        .count())},
  };
}

bool GamepadWorker::SetEnabled(bool enabled) {
  if (enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!connected_) return false;
    enabled_ = true;
    last_heartbeat_ = Clock::now();
    error_.clear();
    return true;
  }
  std::lock_guard<std::mutex> drive_lock(drive_mutex_);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = false;
    cmd_vx_ = 0.0;
    cmd_wz_ = 0.0;
  }
  if (teleop_ != nullptr) teleop_->StopDrive();
  return true;
}

void GamepadWorker::Heartbeat() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (enabled_) {
    last_heartbeat_ = Clock::now();
  }
}

void GamepadWorker::SetSpeedLimits(double max_vx, double max_wz) {
  std::lock_guard<std::mutex> lock(mutex_);
  options_.mapping.max_vx = ClampLimit(max_vx, kGamepadMaxLinearMps);
  options_.mapping.max_wz = ClampLimit(max_wz, kGamepadMaxAngularRadS);
}

void GamepadWorker::MarkDisconnected(const std::string& error, bool stop_drive) {
  std::lock_guard<std::mutex> drive_lock(drive_mutex_);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    connected_ = false;
    enabled_ = false;
    stop_held_ = false;
    cmd_vx_ = 0.0;
    cmd_wz_ = 0.0;
    error_ = error;
    state_ = GamepadState{};
  }
  if (stop_drive && teleop_ != nullptr) teleop_->StopDrive();
}

void GamepadWorker::Loop() {
  LinuxJoystick joystick(options_.device);
  bool drive_sent = false;
  bool prev_stop_held = false;
  auto last_reconnect = Clock::time_point{};

  while (running_.load()) {
    const auto now = Clock::now();

    if (!joystick.IsOpen()) {
      if (now - last_reconnect >= options_.reconnect_interval) {
        last_reconnect = now;
        if (joystick.Open()) {
          {
            std::lock_guard<std::mutex> lock(mutex_);
            connected_ = true;
            enabled_ = false;
            name_ = joystick.name();
            error_.clear();
            state_ = joystick.state();
            last_heartbeat_ = now;
          }
          drive_sent = false;
        } else {
          MarkDisconnected(joystick.error(), drive_sent);
          drive_sent = false;
        }
      }
      const auto idle_sleep = std::max(
          options_.poll_period,
          std::min(options_.reconnect_interval, std::chrono::milliseconds(1000)));
      std::unique_lock<std::mutex> wait_lock(mutex_);
      stop_cv_.wait_for(wait_lock, idle_sleep, [this] { return !running_.load(); });
      continue;
    }

    if (!joystick.Poll()) {
      MarkDisconnected(joystick.error(), drive_sent);
      drive_sent = false;
      prev_stop_held = false;
      std::this_thread::sleep_for(options_.poll_period);
      continue;
    }

    GamepadCommand command;
    bool armed = false;
    bool was_armed = false;
    bool stop_pressed = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      state_ = joystick.state();
      name_ = joystick.name();
      was_armed = enabled_;
      if (enabled_ && (now - last_heartbeat_) > options_.heartbeat_timeout) {
        enabled_ = false;
        error_ = "heartbeat_timeout";
        cmd_vx_ = 0.0;
        cmd_wz_ = 0.0;
      }
      // Always inspect the physical STOP button whenever connected, even if disarmed,
      // so hardware E-Stop cancels Nav2, CommandWorker, and TeleopWorker immediately.
      const GamepadCommand raw_cmd = MapGamepad(state_, options_.mapping);
      stop_pressed = raw_cmd.stop;
      stop_held_ = stop_pressed;
      if (stop_pressed) {
        enabled_ = false;
        cmd_vx_ = 0.0;
        cmd_wz_ = 0.0;
      }
      armed = enabled_;
      if (armed) {
        command = raw_cmd;
        cmd_vx_ = command.vx;
        cmd_wz_ = command.wz;
      } else {
        cmd_vx_ = 0.0;
        cmd_wz_ = 0.0;
      }
    }

    if (stop_pressed && (!prev_stop_held || was_armed || drive_sent)) {
      if (nav_ != nullptr) nav_->Cancel();
      if (command_ != nullptr) command_->Cancel();
      {
        std::lock_guard<std::mutex> drive_lock(drive_mutex_);
        if (teleop_ != nullptr) teleop_->StopDrive();
      }
      drive_sent = false;
    } else if (was_armed && !armed) {
      std::lock_guard<std::mutex> drive_lock(drive_mutex_);
      if (teleop_ != nullptr) teleop_->StopDrive();
      drive_sent = false;
    }
    prev_stop_held = stop_pressed;

    const bool moving = std::abs(command.vx) > 1e-4 || std::abs(command.wz) > 1e-4;
    if (armed && !stop_pressed && moving) {
      std::lock_guard<std::mutex> drive_lock(drive_mutex_);
      bool still_armed = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        still_armed = enabled_ && !stop_held_;
      }
      if (still_armed) {
        if (teleop_ != nullptr) teleop_->SetVelocity(command.vx, command.wz);
        drive_sent = true;
      } else if (drive_sent) {
        if (teleop_ != nullptr) teleop_->StopDrive();
        drive_sent = false;
      }
    } else if (drive_sent) {
      std::lock_guard<std::mutex> drive_lock(drive_mutex_);
      if (teleop_ != nullptr) teleop_->StopDrive();
      drive_sent = false;
    }

    std::this_thread::sleep_for(options_.poll_period);
  }

  if (drive_sent && teleop_ != nullptr) teleop_->StopDrive();
}

}  // namespace umeonigiri_webnav
