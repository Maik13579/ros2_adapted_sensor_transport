# ROS 2 Adapted Sensor Transport

C++ image and point-cloud transport for ROS 2 Jazzy and Lyrical, combining
[REP-2007 type adaptation](https://www.ros.org/reps/rep-2007.html), native
intra-process communication, and existing transport plugins.

## Packages

| Package | Purpose |
| --- | --- |
| [adapted_sensor_transport_core](adapted_sensor_transport_core/README.md) | Shared publication, subscription, and transport filtering |
| [adapted_image_transport](adapted_image_transport/README.md) | Native and adapted images with [image_transport](https://github.com/ros-perception/image_common/tree/jazzy/image_transport) plugins |
| [adapted_point_cloud_transport](adapted_point_cloud_transport/README.md) | Native and adapted point clouds with [point_cloud_transport](https://github.com/ros-perception/point_cloud_transport) plugins |

## Delivery

A publisher owns a native raw endpoint on the base topic and the enabled
non-raw plugin endpoints. Each subscriber explicitly selects one transport.

| Selected transport | Application behavior |
| --- | --- |
| `raw` | Native ROS communication; compatible adapted endpoints in the same process and context can exchange their custom representation |
| A plugin such as `compressed`, `zstd`, or `shm` | The upstream plugin transports the ROS message; adapters convert between it and the application representation |

Ordinary `sensor_msgs/msg/Image` and `sensor_msgs/msg/PointCloud2` types are
supported alongside adapters for those messages. Raw endpoints interoperate
with ordinary ROS publishers, subscribers, and tools.

`publish()` executes synchronously on the calling thread. Plugin decoding and
application callbacks execute through the receiving node's executor. The selected transport remains fixed for the lifetime of the subscription.

Omitting QoS uses the official `rclcpp::SensorDataQoS()` profile. Pass an explicit
QoS argument to select another profile.

Messages are published only through transports with matching subscribers.
Transient-local durability raises `std::invalid_argument` when creating a publisher
or subscriber, because history is not maintained for late subscribers.

## Ownership and intra-process communication

Enable intra-process communication through `rclcpp::NodeOptions` or standard
publisher/subscription options. All participating endpoints must share a process
and `rclcpp::Context`, with compatible QoS.

Publishing a unique pointer transfers ownership into the native path after the
active plugins finish reading the message. Matching adapted endpoints can avoid
conversion to the ROS representation. Conversion and copy behavior follows the endpoint types, QoS settings, and
ownership arrangements.

An adapted message is converted once for the active non-raw plugins. Native ROS
publication may independently require conversion. Encoding runs for non-raw endpoints with subscribers.

## Configuration

Publisher filters are per topic and fixed when the publisher is constructed:

- `enable_pub_plugins`: allowlist of fully qualified publisher plugin identifiers;
  defaults to all discovered publisher plugins.
- `disable_pub_plugins`: blacklist of identifiers; defaults to empty and wins over
  the allowlist. Entries are accepted independently of installed plugin availability.

The native raw endpoint is always available. An upstream `raw` entry in either
list never creates or removes that native endpoint. Plugins listed in the
allowlist must be installed unless excluded by the blacklist. Enabled plugin
loading errors are reported at construction.

Parameter prefixes use the resolved base topic, relative to the node namespace,
with slashes replaced by dots. For a node in `/camera` publishing `image_raw`,
the prefix is `image_raw`. For a root-namespace node publishing
`/camera/image_raw`, it is `camera.image_raw`.

Filters declared by the library are read-only. Parameters already declared by
the application are snapshotted for each new publisher. Recreating the publisher
applies updated configuration values.

## Architecture

See [architecture and ownership](docs/architecture.md) for execution, adaptation,
plugin lifetime, and callback contracts.

## License and maintainer

Apache License 2.0. See [LICENSE](LICENSE).

Maintainer: Maik Knof <maik.knof@gmx.de>.
