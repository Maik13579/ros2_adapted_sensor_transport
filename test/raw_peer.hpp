// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include <chrono>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include "raw_peer_protocol.hpp"
int main(int argc, char ** argv)
{
  if (argc != 2) {return 2;}
  const std::string topic = argv[1];
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("native_peer");
  auto pub = node->create_publisher<Ros>(topic + "/reply", 32);
  bool done = false;
  auto sub = node->create_subscription<Ros>(topic, 32,
      [&](typename Ros::ConstSharedPtr message) {
        pub->publish(*message);
        // Readiness probes can be retried while both DDS paths finish discovery.
        if (message->header.frame_id == kPeerReadyFrame) {return;}
        pub->wait_for_all_acked(std::chrono::seconds(2));
        done = true;
      });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(15);
  while (!done && std::chrono::steady_clock::now() < end) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  rclcpp::shutdown();
  return done ? 0 : 1;
}
