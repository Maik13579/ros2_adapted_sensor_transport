// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include <chrono>
#include <memory>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <adapted_point_cloud_transport/adapted_point_cloud_transport.hpp>

// Applications can attach their own processing state or storage to this type.
struct Frame {sensor_msgs::msg::PointCloud2 sensor;};

template<>
struct rclcpp::TypeAdapter<Frame, sensor_msgs::msg::PointCloud2>
{
  using is_specialized = std::true_type;
  using custom_type = Frame;
  using ros_message_type = sensor_msgs::msg::PointCloud2;
  static void convert_to_ros_message(const Frame & source, ros_message_type & destination)
  {destination = source.sensor;}
  static void convert_to_custom(const ros_message_type & source, Frame & destination)
  {destination.sensor = source;}
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("point_cloud_pipeline",
      rclcpp::NodeOptions().use_intra_process_comms(true));
  using Adapted = rclcpp::TypeAdapter<Frame, sensor_msgs::msg::PointCloud2>;
  auto publisher = adapted_point_cloud_transport::create_publisher<Adapted>(node, "points", 10);
  auto subscription = adapted_point_cloud_transport::create_subscription<Adapted>(node, "points",
    10,
      [logger = node->get_logger()](const std::shared_ptr<const Frame> & frame) {
        RCLCPP_INFO(logger, "Received adapted frame %u x %u", frame->sensor.width,
          frame->sensor.height);
      });
  auto timer = node->create_wall_timer(std::chrono::seconds(1), [publisher, node]() {
        auto frame = std::make_unique<Frame>();
        frame->sensor.header.stamp = node->now();
        frame->sensor.header.frame_id = "sensor";
        frame->sensor.height = 1;
        frame->sensor.width = 1;
        // Geometry codecs such as Draco require all three position fields.
        sensor_msgs::PointCloud2Modifier modifier(frame->sensor);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(1);
        sensor_msgs::PointCloud2Iterator<float> x(frame->sensor, "x");
        sensor_msgs::PointCloud2Iterator<float> y(frame->sensor, "y");
        sensor_msgs::PointCloud2Iterator<float> z(frame->sensor, "z");
        *x = 1.0F;
        *y = 0.0F;
        *z = 0.0F;
        publisher->publish(std::move(frame));
    });
  rclcpp::spin(node);
  // Break the timer's ownership of the publisher and node before teardown.
  timer.reset();
  subscription.reset();
  publisher.reset();
  rclcpp::shutdown();
  return 0;
}
