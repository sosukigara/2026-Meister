// SPDX-License-Identifier: MIT
#pragma once

#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>

namespace umeonigiri_vision
{

/// Declare a parameter once and return its current value on repeated initialization.
template<typename T>
T DeclareOrGetParameter(
  const rclcpp::Node::SharedPtr& node, const std::string& name, T default_value)
{
  if (node->has_parameter(name)) {
    return node->get_parameter(name).get_value<T>();
  }
  return node->declare_parameter<T>(name, std::move(default_value));
}

}  // namespace umeonigiri_vision
