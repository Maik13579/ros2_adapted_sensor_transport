# adapted_sensor_transport_core

Shared C++ implementation for native and adapted sensor transport on ROS 2
Jazzy and Lyrical. The image and point-cloud packages provide the public sensor
APIs; this package supplies their common templates and configuration helpers.

[REP-2007](https://www.ros.org/reps/rep-2007.html) adapters distinguish an
application's custom type from its ROS message representation. The native raw
endpoint retains the adapter type, while plugin endpoints use its ROS message.

## Responsibilities

- Synchronous publication and ownership transfer into native `rclcpp` endpoints.
- Conversion only when active non-raw transports need a ROS message.
- Per-topic publisher allowlists and blacklists.
- Shared-const, unique-pointer, and const-reference subscription callbacks.
- Plugin loader lifetime management.

`SubscriptionOptions` extends `rclcpp::SubscriptionOptions` with a `transport`
string, defaulting to `raw`. Publisher options are ordinary
`rclcpp::PublisherOptions`. Callbacks receive the application message type.

Omitting QoS uses the official `rclcpp::SensorDataQoS()` profile. Pass an explicit
QoS argument to select another profile.

Messages are published only through transports with matching subscribers.
Transient-local durability raises `std::invalid_argument` when creating a publisher
or subscriber, because history is not maintained for late subscribers.

Publisher `get_subscription_count()` sums connections to the native raw
endpoint and all enabled plugin endpoints. Its
`get_intra_process_subscription_count()` describes only the native raw endpoint.
A subscriber's `get_publisher_count()` describes its selected endpoint.

Publisher `get_topic_name()` returns the resolved base topic. Subscriber
`get_topic_name()` returns the actual topic selected by its transport, which can
differ from the base topic. `get_transport()` returns the selected transport.

Endpoint handles use shared ownership. Releasing the last handle releases its
ROS entities and transport plugin instances. One factory set per sensor backend
stays available throughout process cleanup for executor-held callbacks and event handlers.

## Sensor APIs

- [Images](../adapted_image_transport/README.md), using [image_transport](https://github.com/ros-perception/image_common/tree/jazzy/image_transport).
- [Point clouds](../adapted_point_cloud_transport/README.md), using [point_cloud_transport](https://github.com/ros-perception/point_cloud_transport).

Apache-2.0. Maintainer: Maik Knof <maik.knof@gmx.de>.
