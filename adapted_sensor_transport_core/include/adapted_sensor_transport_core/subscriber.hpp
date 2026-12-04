// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef ADAPTED_SENSOR_TRANSPORT_CORE__SUBSCRIBER_HPP_
#define ADAPTED_SENSOR_TRANSPORT_CORE__SUBSCRIBER_HPP_

#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>

#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/type_adapter.hpp>

#include "adapted_sensor_transport_core/options.hpp"
#include "adapted_sensor_transport_core/loaders.hpp"

namespace adapted_sensor_transport_core
{
/// Explicit raw/native or plugin subscription.
template<class MessageT, class Backend>
class Subscriber
{
public:
  using Adapter = rclcpp::TypeAdapter<MessageT>;
  using CustomMessage = typename Adapter::custom_type;
  using RosMessage = typename Adapter::ros_message_type;
  using Plugin = typename Backend::SubscriberPlugin;
  using SharedPtr = std::shared_ptr<Subscriber>;
  static_assert(std::is_same_v<RosMessage, typename Backend::RosMessage>,
    "Message or TypeAdapter ROS type must match the sensor transport");

  /// Subscribe with the standard sensor-data QoS profile.
  template<class Callback>
  Subscriber(
    rclcpp::Node::SharedPtr node, const std::string & topic,
    Callback callback, const SubscriptionOptions & options = {})
  : Subscriber(std::move(node), topic, rclcpp::SensorDataQoS(), std::move(callback), options) {}

  /// Subscribe to exactly the selected transport; missing plugins throw.
  /** Raw subscriptions preserve native rclcpp scheduling and adaptation. Plugin
   * subscriptions decode before converting to the application's custom type.
   * The transport selection remains fixed for the lifetime of this subscription.
   */
  template<class Callback>
  Subscriber(
    rclcpp::Node::SharedPtr node, const std::string & topic, const rclcpp::QoS & qos,
    Callback callback, const SubscriptionOptions & options = {})
  : node_(require_node(std::move(node))),
    topic_(node_->get_node_topics_interface()->resolve_topic_name(topic)),
    transport_(options.transport)
  {
    validate_durability(qos);
    static_assert(
      std::is_invocable_v<Callback, std::shared_ptr<const CustomMessage>>||
      std::is_invocable_v<Callback, std::unique_ptr<CustomMessage>>||
      std::is_invocable_v<Callback, const CustomMessage &>,
      "Callback must accept a shared const message, unique message, or const reference");
    if (transport_ == "raw") {
      raw_ = node_->create_subscription<MessageT>(topic_, qos, std::move(callback), options);
      validate_durability(raw_->get_actual_qos());
      return;
    }
    loaders_ = context_loaders<Backend>(node_);
    plugin_ = loaders_->subscribers.createSharedInstance(Plugin::getLookupName(transport_));
    Backend::subscribe(
      *plugin_, node_, topic_,
      [callback = std::move(callback)](const std::shared_ptr<const RosMessage> & message) mutable {
        // Construct an owned custom representation only when an adapter requires it.
        if constexpr (Adapter::is_specialized::value) {
          auto custom = std::make_unique<CustomMessage>();
          Adapter::convert_to_custom(*message, *custom);
          if constexpr (std::is_invocable_v<Callback, std::unique_ptr<CustomMessage>>) {
            callback(std::move(custom));
          } else {
            callback(*custom);
          }
        } else {
          if constexpr (std::is_invocable_v<Callback, std::shared_ptr<const CustomMessage>>) {
            callback(message);
          } else if constexpr (std::is_invocable_v<Callback, std::unique_ptr<CustomMessage>>) {
            callback(std::make_unique<CustomMessage>(*message));
          } else {
            callback(*message);
          }
        }
      }, qos, options);
    topic_ = plugin_->getTopic();
  }

  /// Return the actual selected endpoint topic, which may be plugin-specific.
  const char * get_topic_name() const {return topic_.c_str();}
  /// Return the fixed transport name from the construction options.
  const std::string & get_transport() const {return transport_;}
  /// Return connections to the selected endpoint.
  size_t get_publisher_count() const
  {
    return raw_ ? raw_->get_publisher_count() : plugin_->getNumPublishers();
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::string topic_;
  std::string transport_;
  std::shared_ptr<Loaders<Backend>> loaders_;
  std::shared_ptr<Plugin> plugin_;
  typename rclcpp::Subscription<MessageT>::SharedPtr raw_;
};
}  // namespace adapted_sensor_transport_core
#endif  // ADAPTED_SENSOR_TRANSPORT_CORE__SUBSCRIBER_HPP_
