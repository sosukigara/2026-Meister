// SPDX-License-Identifier: MIT
// Reads a Linux joystick and forwards stick input to TeleopSink while armed by the Web UI.
#ifndef UMEONIGIRI_WEBNAV_GAMEPAD_WORKER_HPP_
#define UMEONIGIRI_WEBNAV_GAMEPAD_WORKER_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>

#include "umeonigiri_webnav/gamepad_mapping.hpp"
#include "umeonigiri_webnav/linux_joystick.hpp"
#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

struct GamepadWorkerOptions {
  std::string device = "/dev/input/js0";
  GamepadMapping mapping{};
  // The browser polls at 400 ms; five missed polls mean the UI is gone.
  std::chrono::milliseconds heartbeat_timeout{2500};
  std::chrono::milliseconds reconnect_interval{1000};
  // 100 Hz matches the ESP32 command cadence; slower polling aliases the pad's
  // own 100 Hz reports and adds visible lag on direction changes.
  std::chrono::milliseconds poll_period{10};
};

class GamepadWorker : public GamepadSink {
 public:
  explicit GamepadWorker(TeleopSink* teleop, GamepadWorkerOptions options = {},
                         NavSink* nav = nullptr, CommandSink* command = nullptr);
  ~GamepadWorker() override;

  GamepadWorker(const GamepadWorker&) = delete;
  GamepadWorker& operator=(const GamepadWorker&) = delete;

  void Start();
  void Stop();

  nlohmann::json Status() const override;
  bool SetEnabled(bool enabled) override;
  void Heartbeat() override;
  void SetSpeedLimits(double max_vx, double max_wz) override;

 private:
  void Loop();
  void MarkDisconnected(const std::string& error, bool stop_drive);

  TeleopSink* teleop_ = nullptr;
  NavSink* nav_ = nullptr;
  CommandSink* command_ = nullptr;
  GamepadWorkerOptions options_;

  std::thread thread_;
  std::atomic<bool> running_{false};
  std::condition_variable stop_cv_;

  mutable std::mutex mutex_;
  std::mutex drive_mutex_;
  bool connected_ = false;
  bool enabled_ = false;
  std::string device_;
  std::string name_;
  std::string error_;
  GamepadState state_;
  bool stop_held_ = false;
  double cmd_vx_ = 0.0;
  double cmd_wz_ = 0.0;
  std::chrono::steady_clock::time_point last_heartbeat_{};
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_GAMEPAD_WORKER_HPP_
