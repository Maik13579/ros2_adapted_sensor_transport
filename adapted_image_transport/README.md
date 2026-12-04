# adapted_image_transport

C++ image transport for ROS 2 Jazzy and Lyrical using native
`rclcpp` endpoints and [image_transport](https://github.com/ros-perception/image_common/tree/jazzy/image_transport) plugins.
Supports `sensor_msgs::msg::Image` and
[REP-2007 type adapters](https://www.ros.org/reps/rep-2007.html) whose
`ros_message_type` is that sensor message.

## Publisher

```cpp
#include <adapted_image_transport/adapted_image_transport.hpp>

using Message = sensor_msgs::msg::Image;
auto pub = adapted_image_transport::create_publisher<Message>(
  node, "/camera/image_raw");

auto message = std::make_unique<Message>();
// Populate the message.
pub->publish(std::move(message));
```

The `node` argument is an `rclcpp::Node::SharedPtr`. An optional fourth argument
accepts `rclcpp::PublisherOptions`. Publication by const reference is also
supported. The call completes conversion and publication before returning.

Omitting QoS uses the official `rclcpp::SensorDataQoS()` profile. Pass an explicit
QoS argument to select another profile.

Messages are published only through transports with matching subscribers.
Transient-local durability raises `std::invalid_argument` when creating a publisher
or subscriber, because history is not maintained for late subscribers.

For an application representation, define its REP-2007 adapter and use:

```cpp
using Adapted = rclcpp::adapt_type<MyFrame>::as<sensor_msgs::msg::Image>;
auto pub = adapted_image_transport::create_publisher<Adapted>(
  node, "/camera/image_raw");
pub->publish(std::make_unique<MyFrame>());
```

The adapter specialization must provide `custom_type`, `ros_message_type`,
`is_specialized`, `convert_to_ros_message`, and `convert_to_custom` as described
in REP-2007. Applications supply the adapter for their image or point-cloud processing
representation.

## Subscriber

```cpp
auto sub = adapted_image_transport::create_subscription<Message>(
  node, "/camera/image_raw",
  [](std::shared_ptr<const Message> message) {
    // Consume the message.
  });
```

Use the same adapter type as the publisher to receive `MyFrame` on the adapted
path. Callbacks may accept `std::shared_ptr<const MyFrame>`,
`std::unique_ptr<MyFrame>`, or `const MyFrame &`. Ordinary message subscriptions
support those same ownership forms.

Select a plugin with subscription options:

```cpp
adapted_image_transport::SubscriptionOptions options;
options.transport = "compressed";
auto sub = adapted_image_transport::create_subscription<Message>(
  node, "/camera/image_raw",
  [](const Message & message) { /* Consume the decoded message. */ }, options);
```

The selected plugin must be installed. The default `raw` selection uses native
pub/sub on the base topic. Plugin selections remain explicit, including when a
compatible adapted publisher is in the same process. Callback groups and other
standard subscription options are forwarded to the receiving endpoint.

## Intra-process delivery

```cpp
auto node_options = rclcpp::NodeOptions().use_intra_process_comms(true);
auto node = std::make_shared<rclcpp::Node>("sensor", node_options);
```

Compatible raw endpoints in the same process and context can exchange adapted
objects without conversion to `sensor_msgs::msg::Image`. Ordinary external
ROS endpoints use the ROS representation. Conversion and copy requirements
also depend on QoS and ownership; unique-pointer publication enables ownership
transfer, while const-reference publication may copy.

## Publisher filters

For a root-namespace node publishing `/camera/image_raw`:

```yaml
sensor:
  ros__parameters:
    camera.image_raw.enable_pub_plugins: ["image_transport/raw", "image_transport/compressed"]
    camera.image_raw.disable_pub_plugins: ["image_transport/compressed"]
```

Blacklisting wins, so this configuration serves native raw delivery only.
Additional plugin identifiers can be blacklisted in the same array. Filters are
fixed at construction. The native raw endpoint is reserved and remains available
regardless of upstream raw entries in either list.

## Example

`ros2 run adapted_image_transport image_pipeline` starts an adapted publisher and
subscriber in the same process, exchanging owned frames on `image` once per
second. The source in [examples/image_pipeline.cpp](examples/image_pipeline.cpp)
includes a complete REP-2007 adapter specialization.

Apache-2.0. Maintainer: Maik Knof <maik.knof@gmx.de>.
