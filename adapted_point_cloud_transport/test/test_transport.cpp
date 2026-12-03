// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include <adapted_point_cloud_transport/adapted_point_cloud_transport.hpp>
using Ros = sensor_msgs::msg::PointCloud2;
namespace api = adapted_point_cloud_transport;
std::string plugin_package() {return "point_cloud_transport";}
std::string test_prefix() {return "adapted_point_cloud_transport_";}
std::string codec_name() {return "zstd";}
void configure_codec(rclcpp::Node & node) {(void)node;}
Ros make_message()
{
  Ros msg;
  msg.header.frame_id = "sensor";
  msg.height = 1;
  msg.width = 2;
  msg.point_step = 4;
  msg.row_step = 8;
  sensor_msgs::msg::PointField field;
  field.name = "x";
  field.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field.count = 1;
  msg.fields = {field};
  msg.data = {0, 0, 128, 63, 0, 0, 0, 64};
  return msg;
}
#include "../../test/transport_suite.hpp"
