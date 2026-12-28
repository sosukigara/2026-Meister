// SPDX-License-Identifier: MIT
// Pure C++ port interfaces (no ROS types) so HTTP routes can be tested without ROS.
#ifndef UMEONIGIRI_WEBNAV_PORTS_HPP_
#define UMEONIGIRI_WEBNAV_PORTS_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace umeonigiri_webnav {

// yaw is in map frame [rad]. stop=false groups consecutive pass-through points into NavigateThroughPoses.
struct Waypoint {
  double x;
  double y;
  double yaw;
  bool stop = true;
};

// Shared PNG buffer avoids copies on 304; version is an unquoted content hash.
struct MapImage {
  std::shared_ptr<const std::string> bytes;
  std::string version;
};

struct MapSource {
  virtual ~MapSource() = default;

  virtual std::optional<nlohmann::json> Metadata() = 0;

  virtual std::optional<MapImage> RenderPng() = 0;

  virtual std::optional<nlohmann::json> RobotPose() = 0;

  virtual std::vector<Waypoint> CoverageWaypoints(double /*spacing_m*/,
                                                  double /*clearance_m*/) {
    return {};
  }
};

struct NavSink {
  virtual ~NavSink() = default;

  virtual nlohmann::json Status() const = 0;
  virtual void Submit(const std::vector<Waypoint>& waypoints) = 0;
  virtual void Cancel() = 0;
};

struct VisionFrame {
  long seq;
  std::string jpeg;
};

struct VisionSource {
  virtual ~VisionSource() = default;

  virtual nlohmann::json Status() = 0;

  // after_seq = -1 returns the current frame immediately without waiting.
  virtual std::optional<VisionFrame> Latest(long after_seq, double timeout_s) = 0;

  // Signals intent only; subscription lifecycle is managed on the executor thread.
  virtual void SetEnabled(bool enabled) = 0;

  virtual bool IsEnabled() const { return true; }
  virtual bool IsShuttingDown() const { return false; }
  virtual void Shutdown() {}
};

// Implementations must not block HTTP threads for seconds.
struct ModeSink {
  virtual ~ModeSink() = default;

  virtual std::string Mode() = 0;

  virtual std::string SwitchToLocalization() = 0;

  virtual std::string SwitchToMapping() = 0;

  virtual std::vector<std::string> ListMaps() = 0;

  virtual std::string SaveMap(const std::string& name) = 0;

  virtual std::string DeleteMap(const std::string& name) = 0;

  virtual void SetInitialPose(double x, double y, double yaw) = 0;
};

struct Parameter {
  std::string name;
  std::string type;
  nlohmann::json value;
};

struct ParamSource {
  virtual ~ParamSource() = default;

  virtual std::vector<std::string> Nodes() = 0;

  virtual std::string List(const std::string& node,
                           std::vector<Parameter>* parameters) = 0;

  // Set() populates actual with the value applied by the node.
  virtual std::string Set(const std::string& node, const std::string& name,
                          const nlohmann::json& value,
                          nlohmann::json* actual) = 0;
};

struct ArmSink {
  virtual ~ArmSink() = default;

  virtual nlohmann::json Status() const = 0;
  virtual std::string Trigger() = 0;
  virtual std::string ResetSearch() = 0;
  virtual std::string SetStopOnDetect(bool enabled) = 0;
  virtual nlohmann::json ManualStatus() const = 0;
  virtual std::string ManualApply(const nlohmann::json& target) = 0;
  virtual std::string ManualStop() = 0;
};

struct RosbagSink {
  virtual ~RosbagSink() = default;

  virtual nlohmann::json Status() const = 0;
  virtual std::string Start(const std::string& label = "") = 0;
  virtual std::string Stop() = 0;
};

struct CommandSink {
  virtual ~CommandSink() = default;

  virtual nlohmann::json Status() const = 0;
  // Validates and schedules a parsed REP-103 command JSON; returns "" on success or error reason.
  virtual std::string Execute(const nlohmann::json& payload) = 0;
  virtual void Cancel() = 0;
};

struct TeleopSink {
  virtual ~TeleopSink() = default;

  virtual nlohmann::json Status() const = 0;
  // Sets manual velocity command (vx [m/s], wz [rad/s]); watchdog stops drive on lapse.
  virtual std::string SetVelocity(double vx, double wz) = 0;
  virtual void StopDrive() = 0;
  // Sets rocker/bogie target angles [rad] and coupling mode (sync|differential|independent).
  virtual std::string SetSuspension(double rocker_left, double rocker_right,
                                    double bogie_left, double bogie_right,
                                    const std::string& mode) = 0;
  virtual void ResetSuspension() = 0;
};

struct GamepadSink {
  virtual ~GamepadSink() = default;

  virtual nlohmann::json Status() const = 0;
  // Arms/disarms controller driving. Returns false when arming is impossible (no device).
  virtual bool SetEnabled(bool enabled) = 0;
  // UI liveness: an armed controller auto-disarms when the browser stops polling.
  virtual void Heartbeat() = 0;
  virtual void SetSpeedLimits(double max_vx, double max_wz) = 0;
};

// Software E-STOP + FOC arm/stop control (ROS clients live in EstopWorker).
struct EstopSink {
  virtual ~EstopSink() = default;

  virtual nlohmann::json Status() const = 0;
  // Latches /estop=true and requests /foc/stop. Returns "" on success or a diagnostic.
  virtual std::string Engage() = 0;
  // Clears /estop (FOC requires an explicit Arm() afterwards).
  virtual std::string Release() = 0;
  virtual std::string FocArm() = 0;
  virtual std::string FocStop() = 0;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_PORTS_HPP_
