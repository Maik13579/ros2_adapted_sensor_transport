// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef ADAPTED_SENSOR_TRANSPORT_CORE__LOADERS_HPP_
#define ADAPTED_SENSOR_TRANSPORT_CORE__LOADERS_HPP_

#include <pluginlib/class_loader.hpp>

namespace adapted_sensor_transport_core
{
/// Keep plugin factories and code available throughout process cleanup.
/** Executors can retain plugin callbacks beyond the transport handle lifetime.
 * Factory frontends therefore live for the process, matching the upstream
 * transport factories. Destroying them from a late ROS context destructor can
 * access class_loader objects already freed by its global cache cleanup.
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
Loaders<Backend> & plugin_loaders()
{
  // One bounded factory set per backend; class_loader owns its global cache teardown.
  static auto * const loaders = new Loaders<Backend>();
  return *loaders;
}
}  // namespace adapted_sensor_transport_core
#endif  // ADAPTED_SENSOR_TRANSPORT_CORE__LOADERS_HPP_
