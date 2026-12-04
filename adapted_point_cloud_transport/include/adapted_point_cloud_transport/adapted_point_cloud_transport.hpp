// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef ADAPTED_POINT_CLOUD_TRANSPORT__ADAPTED_POINT_CLOUD_TRANSPORT_HPP_
#define ADAPTED_POINT_CLOUD_TRANSPORT__ADAPTED_POINT_CLOUD_TRANSPORT_HPP_

#include <memory>
#include <string>
#include <utility>
#include <adapted_sensor_transport_core/publisher.hpp>
#include <adapted_sensor_transport_core/subscriber.hpp>
#include "adapted_point_cloud_transport/backend.hpp"

namespace adapted_point_cloud_transport
{
using SubscriptionOptions = adapted_sensor_transport_core::SubscriptionOptions;

template<class MessageT>
using Publisher = adapted_sensor_transport_core::Publisher<MessageT, detail::Backend>;
template<class MessageT>
using Subscriber = adapted_sensor_transport_core::Subscriber<MessageT, detail::Backend>;

/// Create a shared publisher handle with synchronous native-style publication.
template<class MessageT>
typename Publisher<MessageT>::SharedPtr create_publisher(
  rclcpp::Node::SharedPtr node, const std::string & topic,
  const rclcpp::QoS & qos = rclcpp::SensorDataQoS(),
  const rclcpp::PublisherOptions & options = {})
{
  return std::make_shared<Publisher<MessageT>>(std::move(node), topic, qos, options);
}

/// Create a subscription with the standard sensor-data QoS profile.
template<class MessageT, class Callback>
typename Subscriber<MessageT>::SharedPtr create_subscription(
  rclcpp::Node::SharedPtr node, const std::string & topic,
  Callback callback, const SubscriptionOptions & options = {})
{
  return std::make_shared<Subscriber<MessageT>>(
    std::move(node), topic, std::move(callback), options);
}

/// Create a shared subscription handle for the explicitly selected transport.
template<class MessageT, class Callback>
typename Subscriber<MessageT>::SharedPtr create_subscription(
  rclcpp::Node::SharedPtr node, const std::string & topic, const rclcpp::QoS & qos,
  Callback callback, const SubscriptionOptions & options = {})
{
  return std::make_shared<Subscriber<MessageT>>(
    std::move(node), topic, qos, std::move(callback), options);
}
}  // namespace adapted_point_cloud_transport
#endif  // ADAPTED_POINT_CLOUD_TRANSPORT__ADAPTED_POINT_CLOUD_TRANSPORT_HPP_
