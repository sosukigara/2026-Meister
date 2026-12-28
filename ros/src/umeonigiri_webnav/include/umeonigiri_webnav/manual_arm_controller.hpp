// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_MANUAL_ARM_CONTROLLER_HPP_
#define UMEONIGIRI_WEBNAV_MANUAL_ARM_CONTROLLER_HPP_

#include <memory>
#include <string>

#include <nlohmann/json.hpp>

namespace rclcpp {
class Node;
}

namespace umeonigiri_webnav {

// Manual Cartesian arm control: fixed-J4 position IK, quintic trajectories, and action clients
// for the existing arm/gripper controllers. Fail-closed on geometry_verified, E-STOP, or auto mission.
class ManualArmController {
 public:
  explicit ManualArmController(std::shared_ptr<rclcpp::Node> node);
  ~ManualArmController();

  ManualArmController(const ManualArmController&) = delete;
  ManualArmController& operator=(const ManualArmController&) = delete;

  void Stop();
  nlohmann::json Status() const;
  std::string Apply(const nlohmann::json& target);
  std::string StopMotion();

 private:
  struct Impl;
  std::shared_ptr<Impl> impl_;
};

}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_MANUAL_ARM_CONTROLLER_HPP_
