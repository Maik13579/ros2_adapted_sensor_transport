// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef ADAPTED_SENSOR_TRANSPORT_CORE__LOADERS_HPP_
#define ADAPTED_SENSOR_TRANSPORT_CORE__LOADERS_HPP_

#include <memory>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

namespace adapted_sensor_transport_core
{
/// Keep plugin code loaded for as long as a context can retain executor entities.
/**
 * Executors may retain subscriptions, event handlers, and their callbacks after
 * the owning plugin handle is released. Unloading its library at that point
 * would invalidate those callbacks and vtables. Context ownership makes loader
 * lifetime independent of a particular wrapper.
 */
template<class Backend>
struct Loaders
{
  Loaders()
  : publishers(Backend::package_name(), Backend::publisher_base()),
    subscribers(Backend::package_name(), Backend::subscriber_base()) {}

  pluginlib::ClassLoader<typename Backend::PublisherPlugin> publishers;
  pluginlib::ClassLoader<typename Backend::SubscriberPlugin> subscribers;
};

template<class Backend>
std::shared_ptr<Loaders<Backend>> context_loaders(const rclcpp::Node::SharedPtr & node)
{
  return node->get_node_base_interface()->get_context()->template get_sub_context<Loaders<Backend>>();
}
}  // namespace adapted_sensor_transport_core
#endif  // ADAPTED_SENSOR_TRANSPORT_CORE__LOADERS_HPP_
