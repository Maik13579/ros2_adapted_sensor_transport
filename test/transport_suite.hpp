// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef ADAPTED_SENSOR_TRANSPORT_TEST__TRANSPORT_SUITE_HPP_
#define ADAPTED_SENSOR_TRANSPORT_TEST__TRANSPORT_SUITE_HPP_

#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <vector>
#include <sys/wait.h>
#include <unistd.h>
#include <signal.h>

template<class RosT>
struct Frame
{
  RosT message;
  inline static std::atomic<int> to_ros{0};
  inline static std::atomic<int> to_custom{0};
};

namespace rclcpp
{
template<class RosT>
struct TypeAdapter<Frame<RosT>, RosT>
{
  using is_specialized = std::true_type;
  using custom_type = Frame<RosT>;
  using ros_message_type = RosT;
  static void convert_to_ros_message(const custom_type & src, RosT & dst)
  {
    ++custom_type::to_ros;
    dst = src.message;
  }
  static void convert_to_custom(const RosT & src, custom_type & dst)
  {
    ++custom_type::to_custom;
    dst.message = src;
  }
};
}  // namespace rclcpp

using Custom = Frame<Ros>;
using Adapted = rclcpp::TypeAdapter<Custom, Ros>;

class TransportTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    Custom::to_ros = 0;
    Custom::to_custom = 0;
    const std::string name = test_prefix() + ::testing::UnitTest::GetInstance()->
      current_test_info()->name();
    topic = "/" + name + "/stream";
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    options.parameter_overrides({rclcpp::Parameter(
        name + ".stream.enable_pub_plugins", std::vector<std::string>{plugin_package() + "/raw"})});
    node = std::make_shared<rclcpp::Node>(name, options);
    executor.add_node(node);
  }
  template<class Predicate>
  bool wait(Predicate predicate, std::chrono::seconds timeout = std::chrono::seconds(5))
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (!predicate() && std::chrono::steady_clock::now() < end) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return predicate();
  }
  std::unique_ptr<Custom> frame()
  {
    auto message = std::make_unique<Custom>();
    message->message = make_message();
    return message;
  }
  rclcpp::Node::SharedPtr node;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::string topic;
  rclcpp::QoS qos{32};
};

TEST_F(TransportTest, OwnedDeliveryPreservesPointerAndNeedsNoConversion)
{
  auto pub = api::create_publisher<Adapted>(node, topic);
  const Custom * received = nullptr;
  auto sub = api::create_subscription<Adapted>(
    node, topic, [&](std::unique_ptr<Custom> message) {received = message.get();});
  ASSERT_EQ(pub->get_intra_process_subscription_count(), 1U);
  auto message = frame();
  const Custom * original = message.get();
  pub->publish(std::move(message));
  EXPECT_EQ(received, nullptr);  // Application callback is still executor scheduled.
  ASSERT_TRUE(wait([&] {return received != nullptr;}));
  EXPECT_EQ(received, original);
  EXPECT_EQ(Custom::to_ros, 0);
  EXPECT_EQ(Custom::to_custom, 0);
  EXPECT_EQ(sub->get_transport(), "raw");
  EXPECT_EQ(std::string(pub->get_topic_name()), topic);
}

TEST_F(TransportTest, SharedConstFanout)
{
  auto pub = api::create_publisher<Adapted>(node, topic, qos);
  std::shared_ptr<const Custom> first, second;
  auto a = api::create_subscription<Adapted>(node, topic, qos,
      [&](std::shared_ptr<const Custom> message) {first = message;});
  auto b = api::create_subscription<Adapted>(node, topic, qos,
      [&](const std::shared_ptr<const Custom> & message) {second = message;});
  auto message = frame();
  const auto original = message.get();
  pub->publish(std::move(message));
  ASSERT_TRUE(wait([&] {return first && second;}));
  EXPECT_EQ(first.get(), original);
  EXPECT_EQ(second.get(), original);
  EXPECT_EQ(Custom::to_ros, 0);
}

TEST_F(TransportTest, MultiplePublishersAndArrivalRemoval)
{
  int count = 0;
  auto sub = api::create_subscription<Adapted>(node, topic, qos,
      [&](std::shared_ptr<const Custom>) {++count;});
  auto a = api::create_publisher<Adapted>(node, topic, qos);
  auto b = api::create_publisher<Adapted>(node, topic, qos);
  a->publish(frame());
  b->publish(frame());
  ASSERT_TRUE(wait([&] {return count == 2;}));
  a.reset();
  b->publish(frame());
  ASSERT_TRUE(wait([&] {return count == 3;}));
  EXPECT_EQ(Custom::to_ros, 0);
}

TEST_F(TransportTest, PlainMessagesAndNativeSubscriber)
{
  auto pub = api::create_publisher<Ros>(node, topic);
  int count = 0;
  auto sub = node->create_subscription<Ros>(topic, rclcpp::SensorDataQoS(),
      [&](typename Ros::ConstSharedPtr message) {
        EXPECT_EQ(message->data, make_message().data); ++count;
      });
  auto reliable = node->create_subscription<Ros>(topic, qos,
      [](typename Ros::ConstSharedPtr) {});
  EXPECT_EQ(pub->get_intra_process_subscription_count(), 1U);
  pub->publish(make_message());
  ASSERT_TRUE(wait([&] {return count == 1;}));
}

TEST_F(TransportTest, NativeRosPublisherFeedsAdaptedSubscription)
{
  auto pub = node->create_publisher<Ros>(topic, rclcpp::SensorDataQoS());
  int count = 0;
  auto sub = api::create_subscription<Adapted>(node, topic,
      [&](std::unique_ptr<Custom> message) {
        EXPECT_EQ(message->message.data, make_message().data); ++count;
      });
  pub->publish(make_message());
  ASSERT_TRUE(wait([&] {return count == 1;}));
  EXPECT_EQ(Custom::to_custom, 1);
}

// rmw_fastrtps 9.x before 9.4.11 reports the buffer-channel writer GID instead
// of the primary publisher GID, so local subscribers receive both IPC and DDS copies.
// Skip only this affected case: https://github.com/ros2/rmw_fastrtps/pull/932.
TEST_F(TransportTest, MixedNativeAndAdaptedSubscribersReceiveOnce)
{
#ifdef ADAPTED_SENSOR_TRANSPORT_FASTDDS_GID_BUG
  GTEST_SKIP() << "rmw_fastrtps 9.x before 9.4.11 duplicates mixed intra-process/DDS delivery";
#endif
  auto pub = api::create_publisher<Adapted>(node, topic, qos);
  int local = 0, standard = 0, matched = 0;
  auto adapted = api::create_subscription<Adapted>(node, topic, qos,
      [&](std::shared_ptr<const Custom>) {++local;});
  rclcpp::SubscriptionOptions options;
  options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  options.event_callbacks.matched_callback = [&](rclcpp::MatchedInfo & info) {
      matched = info.current_count;
    };
  auto normal = node->create_subscription<Ros>(topic, qos,
      [&](typename Ros::ConstSharedPtr message) {
        EXPECT_EQ(message->data, make_message().data); ++standard;
      }, options);
  // DDS discovery completes independently at each endpoint. Wait for the reader
  // as well as the writer before sending this volatile, single-sample publication.
  ASSERT_TRUE(wait([&] {return pub->get_subscription_count() == 2 && matched == 1;}))
    << "subscriptions=" << pub->get_subscription_count() << ", native matches=" << matched;
  ASSERT_EQ(pub->get_intra_process_subscription_count(), 1U);
  pub->publish(frame());
  ASSERT_EQ(Custom::to_ros, 1);
  ASSERT_TRUE(wait([&] {return local >= 1 && standard >= 1;}))
    << "adapted deliveries=" << local << ", native deliveries=" << standard;
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(150);
  while (std::chrono::steady_clock::now() < end) {executor.spin_some();}
  EXPECT_EQ(local, 1);
  EXPECT_EQ(standard, 1);
  EXPECT_EQ(Custom::to_ros, 1);
}

TEST_F(TransportTest, NoSubscribersNeedsNoAdaptation)
{
  for (const bool ipc_enabled : {false, true}) {
    SCOPED_TRACE(ipc_enabled);
    rclcpp::PublisherOptions options;
    options.use_intra_process_comm = ipc_enabled ?
      rclcpp::IntraProcessSetting::Enable : rclcpp::IntraProcessSetting::Disable;
    auto pub = api::create_publisher<Adapted>(node, topic, qos, options);
    pub->publish(frame());
    const auto message = frame();
    pub->publish(*message);
    EXPECT_EQ(Custom::to_ros, 0);
    EXPECT_THROW(pub->publish(std::unique_ptr<Custom>{}), std::invalid_argument);
  }
}

TEST_F(TransportTest, TransientLocalIsRejected)
{
  const auto retained = rclcpp::QoS(1).transient_local();
  EXPECT_THROW(api::create_publisher<Adapted>(node, topic, retained), std::invalid_argument);
  EXPECT_THROW(api::create_publisher<Ros>(node, topic, retained), std::invalid_argument);
  for (const auto & transport : {std::string("raw"), codec_name()}) {
    api::SubscriptionOptions options;
    options.transport = transport;
    EXPECT_THROW(api::create_subscription<Adapted>(node, topic, retained,
      [](const Custom &) {}, options), std::invalid_argument);
  }
}

TEST_F(TransportTest, PublishDoesNotCoalesceMessages)
{
  auto pub = api::create_publisher<Adapted>(node, topic, qos);
  int count = 0;
  auto sub = api::create_subscription<Adapted>(node, topic, qos,
      [&](const Custom &) {++count;});
  for (int i = 0; i < 10; ++i) {
    pub->publish(frame());
                                                      }
  ASSERT_TRUE(wait([&] {return count == 10;}));
}

TEST_F(TransportTest, RemappingAndNamespaces)
{
  auto renamed = std::make_shared<rclcpp::Node>("remapping", "/robot", rclcpp::NodeOptions()
      .use_intra_process_comms(true).arguments({"--ros-args", "-r", "input:=output"})
      .parameter_overrides({rclcpp::Parameter("output.enable_pub_plugins",
        std::vector<std::string>{plugin_package() + "/raw"})}));
  executor.add_node(renamed);
  auto pub = api::create_publisher<Adapted>(renamed, "input", qos);
  int count = 0;
  auto sub = api::create_subscription<Adapted>(renamed, "output", qos,
      [&](const Custom &) {++count;});
  EXPECT_EQ(std::string(pub->get_topic_name()), "/robot/output");
  pub->publish(frame());
  ASSERT_TRUE(wait([&] {return count == 1;}));
}

TEST_F(TransportTest, CallbackGroupIsForwarded)
{
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  api::SubscriptionOptions options;
  options.callback_group = group;
  int count = 0;
  auto pub = api::create_publisher<Adapted>(node, topic);
  auto sub = api::create_subscription<Adapted>(node, topic,
      [&](const Custom &) {++count;}, options);
  pub->publish(frame());
  executor.spin_some();
  EXPECT_EQ(count, 0);
  executor.add_callback_group(group, node->get_node_base_interface());
  ASSERT_TRUE(wait([&] {return count == 1;}));
}

TEST_F(TransportTest, RealPluginRoundTripIsExplicitAndSynchronous)
{
  auto transport_node = std::make_shared<rclcpp::Node>("plugin_roundtrip", rclcpp::NodeOptions()
      .use_intra_process_comms(false).parameter_overrides({
    rclcpp::Parameter("encoded.enable_pub_plugins", std::vector<std::string>{
      plugin_package() + "/raw", plugin_package() + "/" + codec_name()})}));
  configure_codec(*transport_node);
  executor.add_node(transport_node);
  auto pub = api::create_publisher<Adapted>(transport_node, "/encoded");
  api::SubscriptionOptions options;
  options.transport = codec_name();
  int count = 0;
  auto sub = api::create_subscription<Adapted>(transport_node, "/encoded",
      [&](const std::shared_ptr<const Custom> & message) {
        EXPECT_EQ(message->message.data, make_message().data); ++count;
      }, options);
  ASSERT_TRUE(wait([&] {
      return pub->get_subscription_count() == 1 && sub->get_publisher_count() == 1;
    }));
  EXPECT_EQ(sub->get_transport(), codec_name());
  pub->publish(frame());
  EXPECT_EQ(Custom::to_ros, 1);  // Plugin-only delivery converts once even with IPC disabled.
  const auto message = frame();
  pub->publish(*message);
  EXPECT_EQ(Custom::to_ros, 2);
  ASSERT_TRUE(wait([&] {return count == 2;}));
  EXPECT_EQ(Custom::to_custom, 2);
  EXPECT_EQ(pub->get_intra_process_subscription_count(), 0U);
}

TEST_F(TransportTest, InstalledButUnusedPluginDoesNotConvert)
{
  auto transport_node = std::make_shared<rclcpp::Node>("unused_plugin", rclcpp::NodeOptions()
      .use_intra_process_comms(true).parameter_overrides({
    rclcpp::Parameter("unused.enable_pub_plugins", std::vector<std::string>{
      plugin_package() + "/" + codec_name()})}));
  auto pub = api::create_publisher<Adapted>(transport_node, "/unused", qos);
  pub->publish(frame());
  EXPECT_EQ(Custom::to_ros, 0);
}

TEST_F(TransportTest, InvalidTransportFailsAtConstruction)
{
  api::SubscriptionOptions options;
  options.transport = "does_not_exist";
  EXPECT_THROW(api::create_subscription<Adapted>(node, topic, qos,
    [](const Custom &) {}, options), pluginlib::PluginlibException);
}

TEST_F(TransportTest, SeparateContextsUseRosRepresentation)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  {
    auto other = std::make_shared<rclcpp::Node>("other_context",
        rclcpp::NodeOptions().context(context).use_intra_process_comms(true));
    rclcpp::ExecutorOptions settings;
    settings.context = context;
    rclcpp::executors::SingleThreadedExecutor receiver(settings);
    receiver.add_node(other);
    int count = 0, matched = 0;
    api::SubscriptionOptions options;
    options.event_callbacks.matched_callback = [&](rclcpp::MatchedInfo & info) {
        matched = info.current_count;
      };
    auto pub = api::create_publisher<Adapted>(node, topic, qos);
    auto sub = api::create_subscription<Adapted>(other, topic, qos,
        [&](const Custom & message) {
          EXPECT_EQ(message.message.data, make_message().data); ++count;
        }, options);
    // The second context owns a separate DDS participant and executor. Process
    // its match event before publishing the single volatile sample.
    ASSERT_TRUE(wait([&] {
        receiver.spin_some();
        return pub->get_subscription_count() == 1 && matched == 1;
      })) << "subscriptions=" << pub->get_subscription_count() << ", receiver matches=" << matched;
    ASSERT_EQ(pub->get_intra_process_subscription_count(), 0U);
    pub->publish(frame());
    ASSERT_EQ(Custom::to_ros, 1);
    ASSERT_TRUE(wait([&] {receiver.spin_some(); return count >= 1;}))
      << "deliveries=" << count << ", conversions to custom=" << Custom::to_custom.load();
    EXPECT_EQ(count, 1);
    EXPECT_EQ(Custom::to_custom, 1);
  }
  context->shutdown("done");
}

TEST_F(TransportTest, IncompatibleQosDoesNotMatch)
{
  auto pub = api::create_publisher<Adapted>(node, topic, rclcpp::QoS(1).best_effort());
  int count = 0;
  auto sub = api::create_subscription<Adapted>(node, topic, rclcpp::QoS(1).reliable(),
      [&](const Custom &) {++count;});
  EXPECT_EQ(pub->get_intra_process_subscription_count(), 0U);
  pub->publish(frame());
  executor.spin_some();
  EXPECT_EQ(count, 0);
}

TEST_F(TransportTest, DestroyedPublisherReleasesNativeEndpoint)
{
  auto sub = api::create_subscription<Adapted>(node, topic, qos, [](const Custom &) {});
  auto pub = api::create_publisher<Adapted>(node, topic, qos);
  ASSERT_TRUE(wait([&] {return sub->get_publisher_count() == 1;}));
  pub.reset();
  EXPECT_TRUE(wait([&] {return sub->get_publisher_count() == 0;}));
}

TEST_F(TransportTest, PluginAndLocalAdaptedConsumersPreserveOwnership)
{
  auto transport_node = std::make_shared<rclcpp::Node>("mixed_plugin", rclcpp::NodeOptions()
      .use_intra_process_comms(true).parameter_overrides({
    rclcpp::Parameter("mixed.enable_pub_plugins", std::vector<std::string>{
      plugin_package() + "/" + codec_name()})}));
  executor.add_node(transport_node);
  auto pub = api::create_publisher<Adapted>(transport_node, "/mixed", qos);
  const Custom * received = nullptr;
  auto local = api::create_subscription<Adapted>(transport_node, "/mixed", qos,
      [&](std::unique_ptr<Custom> message) {received = message.get();});
  api::SubscriptionOptions options;
  options.transport = codec_name();
  int encoded = 0;
  auto wire = api::create_subscription<Ros>(transport_node, "/mixed", qos,
      [&](std::unique_ptr<Ros> message) {EXPECT_FALSE(message->data.empty()); ++encoded;}, options);
  ASSERT_TRUE(wait([&] {return pub->get_subscription_count() == 2;}));
  auto message = frame();
  const auto original = message.get();
  pub->publish(std::move(message));
  EXPECT_EQ(Custom::to_ros, 1);
  ASSERT_TRUE(wait([&] {return received && encoded == 1;}));
  EXPECT_EQ(received, original);
}

TEST_F(TransportTest, ConcurrentPublicationsUseNativeQueueSemantics)
{
  auto pub = api::create_publisher<Adapted>(node, topic, qos);
  int count = 0;
  auto sub = api::create_subscription<Adapted>(node, topic, qos, [&](const Custom &) {++count;});
  auto send = [&] {
      for (int i = 0; i < 10; ++i) {
        pub->publish(frame());
      }
    };
  std::thread a(send), b(send);
  a.join(); b.join();
  ASSERT_TRUE(wait([&] {return count == 20;}));
}

TEST_F(TransportTest, ExistingSharedMemoryPluginRoundTrip)
{
  const auto loaders = adapted_sensor_transport_core::context_loaders<api::detail::Backend>(node);
  if (!loaders->publishers.isClassAvailable(plugin_package() + "/shm_pub") ||
    !loaders->subscribers.isClassAvailable(plugin_package() + "/shm_sub"))
  {
    GTEST_SKIP() << "Optional upstream shared-memory plugin is not installed";
  }
  auto transport_node = std::make_shared<rclcpp::Node>("shm_plugin", rclcpp::NodeOptions()
      .parameter_overrides({rclcpp::Parameter("shared.enable_pub_plugins",
        std::vector<std::string>{plugin_package() + "/shm"})}));
  executor.add_node(transport_node);
  auto pub = api::create_publisher<Adapted>(transport_node, "/shared", qos);
  api::SubscriptionOptions options;
  options.transport = "shm";
  bool received = false;
  auto sub = api::create_subscription<Adapted>(transport_node, "/shared", qos,
      [&](const Custom & message) {
        EXPECT_EQ(message.message.data, make_message().data); received = true;
      }, options);
  ASSERT_TRUE(wait([&] {return pub->get_subscription_count() > 0;}));
  pub->publish(frame());
  EXPECT_EQ(Custom::to_ros, 1);
  ASSERT_TRUE(wait([&] {return received;}));
}

TEST_F(TransportTest, SeparateProcessNativeRoundTrip)
{
  int received = 0;
  auto pub = api::create_publisher<Adapted>(node, topic, qos);
  auto sub = api::create_subscription<Adapted>(node, topic + "/reply", qos,
      [&](const Custom & message) {
        EXPECT_EQ(message.message.data, make_message().data); ++received;
      });
  const pid_t child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    execl(RAW_PEER_PATH, RAW_PEER_PATH, topic.c_str(), static_cast<char *>(nullptr));
    _exit(127);
  }
  const bool matched = wait([&] {return pub->get_subscription_count() > 0;});
  bool delivered = false;
  if (matched) {
    pub->publish(frame());
    delivered = wait([&] {return received > 0;});
  }
  int status = 0;
  bool reaped = false;
  const bool exited = wait([&] {
        if (!reaped) {reaped = waitpid(child, &status, WNOHANG) == child;}
        return reaped;
    });
  if (!exited) {kill(child, SIGKILL); waitpid(child, &status, 0);}
  EXPECT_TRUE(matched);
  EXPECT_TRUE(delivered);
  EXPECT_TRUE(exited);
  EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}
#endif  // ADAPTED_SENSOR_TRANSPORT_TEST__TRANSPORT_SUITE_HPP_
