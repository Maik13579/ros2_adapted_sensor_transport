// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include <adapted_image_transport/adapted_image_transport.hpp>
using Ros = sensor_msgs::msg::Image;
namespace api = adapted_image_transport;
std::string plugin_package() {return "image_transport";}
std::string test_prefix() {return "adapted_image_transport_";}
std::string codec_name() {return "compressed";}
void configure_codec(rclcpp::Node & node)
{
  node.declare_parameter("encoded.compressed.format", "png");
}
Ros make_message()
{
  Ros msg;
  msg.header.frame_id = "sensor";
  msg.height = 1;
  msg.width = 2;
  msg.encoding = "rgb8";
  msg.step = 6;
  msg.data = {1, 2, 3, 4, 5, 6};
  return msg;
}
#include "../../test/transport_suite.hpp"
