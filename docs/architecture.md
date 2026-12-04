# Architecture

## Native raw endpoint

Each sensor publisher creates exactly one native `rclcpp::Publisher<MessageT>`
on the resolved base topic. `MessageT` is either the ordinary ROS sensor message
or a REP-2007 adapter. Each raw subscriber uses the same native template type.
Matching, adaptation, intra-process delivery, and DDS duplicate suppression are
handled by `rclcpp`.

Node and endpoint options determine whether intra-process communication is
active. Native ROS matching and diagnostics handle incompatible QoS. Multiple publishers remain independent ROS
publishers, matched by the native ROS middleware.

## Non-raw endpoints

The image and cloud backends use the existing upstream pluginlib base classes.
Filters are applied before publisher plugins are instantiated. Subscriptions
load only their explicitly selected transport. Plugins choose their own wire
message and endpoint topic. The wrapper uses the topic reported by the plugin.

The native raw endpoint exclusively serves raw publication. An empty non-raw
selection is valid. Loading an unavailable or broken enabled plugin raises an
exception during construction.

The backend helpers prefer the node-interface and `rclcpp::QoS` APIs supplied by
Lyrical. Overload detection selects the node-pointer and RMW-QoS APIs on Jazzy.

## Publication and ownership

Each publication checks the subscriber count of each non-raw endpoint.
When any need the adapted message's ROS representation, one conversion supplies
all of them. They finish borrowing before the original owned custom message is
moved into the native publisher. Raw publication runs only when native DDS or
intra-process subscribers match. Both counts are checked because intra-process
matching can complete before DDS discovery. Plugin publication failures propagate
to the caller and prevent that invocation from reaching the native publication.
Delivery to earlier endpoints remains completed when a later plugin raises.

Transient-local durability raises `std::invalid_argument` at publisher or subscriber
construction because publication only runs for connected subscribers. Both the
requested QoS and the resolved native raw QoS are checked.

The native publisher independently decides whether it needs a ROS conversion
for its consumers. Plain ROS messages are passed to plugins without adaptation.
A const-reference publication retains native copy semantics.
Concurrent publications through one handle are serialized to protect the
compression contexts owned by upstream codecs.

All publication work runs synchronously on the calling thread.

## Subscription callbacks

Raw callbacks are supplied directly to the native subscription. Non-raw
callbacks run after the upstream decoder supplies a ROS message. Adapted
subscriptions then convert that message into an owned custom object and deliver
it with the requested callback ownership form.

Shared-const and const-reference callbacks can borrow decoded ordinary ROS
messages. A unique-pointer callback requires an owned copy when the upstream
plugin supplies a shared const ROS message. Conversion and application exceptions
follow normal executor exception handling.

## Lifetime

Handles use shared ownership. Their endpoint objects keep the node alive, and
subscriptions capture the application callback without capturing the wrapper.
One plugin factory set per sensor backend lives for the process, keeping shared-library
code valid for executor-retained event handlers and callback objects throughout cleanup.
Factory frontends remain available while class_loader releases its global library cache.
