// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef ADAPTED_IMAGE_TRANSPORT__BACKEND_HPP_
#define ADAPTED_IMAGE_TRANSPORT__BACKEND_HPP_

#include <memory>
#include <string>
#include <image_transport/publisher_plugin.hpp>
#include <image_transport/subscriber_plugin.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <rclcpp/rclcpp.hpp>

namespace adapted_image_transport
{
namespace detail
{
struct Backend
{
  using RosMessage = sensor_msgs::msg::Image;
  using PublisherPlugin = image_transport::PublisherPlugin;
  using SubscriberPlugin = image_transport::SubscriberPlugin;
  static std::string package_name() {return "image_transport";}
  static std::string publisher_base() {return "image_transport::PublisherPlugin";}
  static std::string subscriber_base() {return "image_transport::SubscriberPlugin";}

  static void advertise(
    PublisherPlugin & plugin, const rclcpp::Node::SharedPtr & node,
    const std::string & topic, const rclcpp::QoS & qos,
    const rclcpp::PublisherOptions & options)
  {
    advertise_impl(plugin, node, topic, qos, options, 0);
  }

  static void subscribe(
    SubscriberPlugin & plugin, const rclcpp::Node::SharedPtr & node,
    const std::string & topic, const SubscriberPlugin::Callback & callback,
    const rclcpp::QoS & qos, const rclcpp::SubscriptionOptions & options)
  {
    subscribe_impl(plugin, node, topic, callback, qos, options, 0);
  }

private:
  // Prefer node interfaces and rclcpp::QoS on Lyrical; use the Jazzy API otherwise.
  template<class PluginT>
  static auto advertise_impl(
    PluginT & plugin, const rclcpp::Node::SharedPtr & node,
    const std::string & topic, const rclcpp::QoS & qos,
    const rclcpp::PublisherOptions & options, int)
  -> decltype(plugin.advertise(*node, topic, qos, options), void())
  {
    plugin.advertise(*node, topic, qos, options);
  }

  template<class PluginT>
  static void advertise_impl(
    PluginT & plugin, const rclcpp::Node::SharedPtr & node,
    const std::string & topic, const rclcpp::QoS & qos,
    const rclcpp::PublisherOptions & options, long)
  {
    plugin.advertise(node.get(), topic, qos.get_rmw_qos_profile(), options);
  }

  template<class PluginT>
  static auto subscribe_impl(
    PluginT & plugin, const rclcpp::Node::SharedPtr & node,
    const std::string & topic, const SubscriberPlugin::Callback & callback,
    const rclcpp::QoS & qos, const rclcpp::SubscriptionOptions & options, int)
  -> decltype(plugin.subscribe(*node, topic, callback, qos, options), void())
  {
    plugin.subscribe(*node, topic, callback, qos, options);
  }

  template<class PluginT>
  static void subscribe_impl(
    PluginT & plugin, const rclcpp::Node::SharedPtr & node,
    const std::string & topic, const SubscriberPlugin::Callback & callback,
    const rclcpp::QoS & qos, const rclcpp::SubscriptionOptions & options, long)
  {
    plugin.subscribe(node.get(), topic, callback, qos.get_rmw_qos_profile(), options);
  }
};
}  // namespace detail
}  // namespace adapted_image_transport
#endif  // ADAPTED_IMAGE_TRANSPORT__BACKEND_HPP_
