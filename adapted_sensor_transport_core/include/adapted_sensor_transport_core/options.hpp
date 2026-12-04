// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef ADAPTED_SENSOR_TRANSPORT_CORE__OPTIONS_HPP_
#define ADAPTED_SENSOR_TRANSPORT_CORE__OPTIONS_HPP_

#include <algorithm>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace adapted_sensor_transport_core
{
/// Standard ROS subscription options with an explicit transport selection.
struct SubscriptionOptions : rclcpp::SubscriptionOptions
{
  std::string transport = "raw";
};

/// Require a live node handle before any native interfaces are dereferenced.
inline rclcpp::Node::SharedPtr require_node(rclcpp::Node::SharedPtr node)
{
  if (!node) {throw std::invalid_argument("A sensor transport requires a node");}
  return node;
}

/// Reject retained-history QoS because publication requires connected subscribers.
inline void validate_durability(const rclcpp::QoS & qos)
{
  if (qos.durability() == rclcpp::DurabilityPolicy::TransientLocal) {
    throw std::invalid_argument(
            "Transient-local durability is not supported: "
            "sensor transports publish only while subscribers are connected");
  }
}

/// Derive filter parameter names from a resolved topic relative to the node namespace.
inline std::string parameter_prefix(const rclcpp::Node & node, const std::string & topic)
{
  const std::string ns = node.get_effective_namespace();
  std::string result = topic;
  if (ns != "/" && result.compare(0, ns.size() + 1, ns + "/") == 0) {
    result.erase(0, ns.size());
  }
  if (!result.empty() && result.front() == '/') {result.erase(0, 1);}
  std::replace(result.begin(), result.end(), '/', '.');
  return result;
}

/// Declare an immutable filter, or snapshot an application-declared parameter.
inline std::vector<std::string> filter_parameter(
  rclcpp::Node & node, const std::string & name, const std::vector<std::string> & defaults)
{
  if (!node.has_parameter(name)) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = "Publisher transport plugin identifiers, fixed at construction.";
    descriptor.read_only = true;
    return node.declare_parameter<std::vector<std::string>>(name, defaults, descriptor);
  }
  // Snapshot parameters already declared by the application.
  return node.get_parameter(name).as_string_array();
}

/// Apply the denylist before validating the allowlist and reserve native raw delivery.
inline std::vector<std::string> enabled_plugins(
  rclcpp::Node & node, const std::string & topic,
  const std::vector<std::string> & classes, const std::string & raw_identifier)
{
  std::vector<std::string> discovered;
  for (const auto & name : classes) {
    if (name.size() >= 4 && name.compare(name.size() - 4, 4, "_pub") == 0) {
      discovered.push_back(name.substr(0, name.size() - 4));
    }
  }
  const auto prefix = parameter_prefix(node, topic);
  const auto allowed = filter_parameter(node, prefix + ".enable_pub_plugins", discovered);
  const auto denied = filter_parameter(node, prefix + ".disable_pub_plugins", {});
  const std::set<std::string> denyset(denied.begin(), denied.end());
  std::set<std::string> selected;
  for (const auto & name : allowed) {
    if (name == raw_identifier || denyset.count(name)) {continue;}
    if (std::find(discovered.begin(), discovered.end(), name) == discovered.end()) {
      throw std::invalid_argument("Unknown publisher transport plugin: " + name);
    }
    selected.insert(name + "_pub");
  }
  return {selected.begin(), selected.end()};
}
}  // namespace adapted_sensor_transport_core
#endif  // ADAPTED_SENSOR_TRANSPORT_CORE__OPTIONS_HPP_
