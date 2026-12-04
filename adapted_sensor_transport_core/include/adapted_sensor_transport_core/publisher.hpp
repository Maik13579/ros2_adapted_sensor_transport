// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef ADAPTED_SENSOR_TRANSPORT_CORE__PUBLISHER_HPP_
#define ADAPTED_SENSOR_TRANSPORT_CORE__PUBLISHER_HPP_

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/type_adapter.hpp>

#include "adapted_sensor_transport_core/options.hpp"
#include "adapted_sensor_transport_core/loaders.hpp"

namespace adapted_sensor_transport_core
{
/// Native raw publication plus explicitly filtered upstream transport endpoints.
template<class MessageT, class Backend>
class Publisher
{
public:
  using Adapter = rclcpp::TypeAdapter<MessageT>;
  using CustomMessage = typename Adapter::custom_type;
  using RosMessage = typename Adapter::ros_message_type;
  using NativePublisher = rclcpp::Publisher<MessageT>;
  using Plugin = typename Backend::PublisherPlugin;
  using SharedPtr = std::shared_ptr<Publisher>;
  static_assert(std::is_same_v<RosMessage, typename Backend::RosMessage>,
    "Message or TypeAdapter ROS type must match the sensor transport");

  /// Construct the native raw endpoint and all enabled non-raw endpoints.
  /** Filters are read once. Unknown or unloadable enabled plugins throw; an empty
   * non-raw selection is valid. QoS and options are forwarded to each endpoint.
   */
  Publisher(
    rclcpp::Node::SharedPtr node, const std::string & topic,
    const rclcpp::QoS & qos = rclcpp::SensorDataQoS(),
    const rclcpp::PublisherOptions & options = {})
  : node_(require_node(std::move(node))),
    topic_(node_->get_node_topics_interface()->resolve_topic_name(topic)),
    loaders_(context_loaders<Backend>(node_))
  {
    validate_durability(qos);
    const auto selected = enabled_plugins(
      *node_, topic_, loaders_->publishers.getDeclaredClasses(), Backend::package_name() + "/raw");
    for (const auto & name : selected) {
      auto plugin = loaders_->publishers.createSharedInstance(name);
      Backend::advertise(*plugin, node_, topic_, qos, options);
      plugins_.push_back(std::move(plugin));
    }
    raw_ = node_->create_publisher<MessageT>(topic_, qos, options);
    validate_durability(raw_->get_actual_qos());
  }

  /// Publish a borrowed message synchronously; native delivery may copy it.
  void publish(const CustomMessage & message) const
  {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    publish_plugins(message);
    if (has_raw_subscribers()) {raw_->publish(message);}
  }

  /// Borrow for active plugins, then transfer ownership when raw subscribers match.
  /** A null pointer throws. Plugin/adaptation errors propagate to the caller;
   * the native publication is attempted only after all plugin calls succeed.
   */
  void publish(std::unique_ptr<CustomMessage> message) const
  {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (!message) {throw std::invalid_argument("Cannot publish a null message");}
    // All borrowing transports finish before native rclcpp receives ownership.
    publish_plugins(*message);
    if (has_raw_subscribers()) {raw_->publish(std::move(message));}
  }

  /// Return the resolved public base topic.
  const char * get_topic_name() const {return raw_->get_topic_name();}

  /// Sum raw and plugin endpoint connection counts.
  size_t get_subscription_count() const
  {
    size_t count = raw_->get_subscription_count();
    for (const auto & plugin : plugins_) {count += plugin->getNumSubscribers();}
    return count;
  }

  /// Return native raw intra-process connections, including ROS-message consumers.
  size_t get_intra_process_subscription_count() const
  {
    return raw_->get_intra_process_subscription_count();
  }

private:
  bool has_raw_subscribers() const
  {
    // Native IPC matching can complete before DDS discovery reports the same endpoint.
    return raw_->get_subscription_count() > 0 || raw_->get_intra_process_subscription_count() > 0;
  }

  void publish_plugins(const CustomMessage & message) const
  {
    if constexpr (Adapter::is_specialized::value) {
      // Lazily construct one ROS representation for the active plugin calls.
      std::optional<RosMessage> converted;
      for (const auto & plugin : plugins_) {
        if (plugin->getNumSubscribers() == 0) {continue;}
        if (!converted) {
          converted.emplace();
          Adapter::convert_to_ros_message(message, *converted);
        }
        plugin->publish(*converted);
      }
    } else {
      for (const auto & plugin : plugins_) {
        if (plugin->getNumSubscribers() > 0) {plugin->publish(message);}
      }
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::string topic_;
  std::shared_ptr<Loaders<Backend>> loaders_;
  // Upstream codecs can own mutable compression contexts even in const methods.
  // Serialize publication so concurrent callers cannot enter those contexts together.
  mutable std::mutex publish_mutex_;
  std::vector<std::shared_ptr<Plugin>> plugins_;
  typename NativePublisher::SharedPtr raw_;
};
}  // namespace adapted_sensor_transport_core
#endif  // ADAPTED_SENSOR_TRANSPORT_CORE__PUBLISHER_HPP_
