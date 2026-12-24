// SPDX-License-Identifier: MIT
#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rcl_interfaces/msg/parameter_value.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/list_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "umeonigiri_webnav/ports.hpp"

namespace umeonigiri_webnav {

class ParamWorker : public ParamSource {
 public:
  explicit ParamWorker(rclcpp::Node::SharedPtr shared_node = nullptr);
  ~ParamWorker() override;

  ParamWorker(const ParamWorker&) = delete;
  ParamWorker& operator=(const ParamWorker&) = delete;

  // Call before rclcpp::shutdown().
  void Stop();

  std::vector<std::string> Nodes() override;
  std::string List(const std::string& node,
                   std::vector<Parameter>* parameters) override;
  std::string Set(const std::string& node, const std::string& name,
                  const nlohmann::json& value, nlohmann::json* actual) override;

  // Validates and normalizes to a fully-qualified ROS node name.
  static bool NormalizeNode(const std::string& node, std::string* out);
  static bool FromJson(const nlohmann::json& value, uint8_t type,
                       rcl_interfaces::msg::ParameterValue* out, std::string* error);

 private:
  using ListParameters = rcl_interfaces::srv::ListParameters;
  using GetParameters = rcl_interfaces::srv::GetParameters;
  using SetParameters = rcl_interfaces::srv::SetParameters;
  using ParameterValue = rcl_interfaces::msg::ParameterValue;
  using ParameterType = rcl_interfaces::msg::ParameterType;

  struct Clients {
    rclcpp::Client<ListParameters>::SharedPtr list;
    rclcpp::Client<GetParameters>::SharedPtr get;
    rclcpp::Client<SetParameters>::SharedPtr set;
  };

  // Caches per-node service clients to avoid repeated discovery latency.
  std::shared_ptr<Clients> ClientsFor(const std::string& node);

  std::string GetOne(const std::shared_ptr<Clients>& clients,
                     const std::string& name, ParameterValue* value);

  static std::string TypeName(uint8_t type);
  static nlohmann::json ToJson(const ParameterValue& value);

  rclcpp::Node::SharedPtr node_;
  bool owns_executor_ = true;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spinner_;
  // Serializes List/Set calls.
  std::mutex busy_;
  std::mutex clients_mutex_;
  std::map<std::string, std::shared_ptr<Clients>> clients_;
};

}  // namespace umeonigiri_webnav

