// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <adapted_sensor_transport_core/options.hpp>

class FilterTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(FilterTest, DefaultsAndRawReservation)
{
  auto node = std::make_shared<rclcpp::Node>("filters");
  const auto plugins = adapted_sensor_transport_core::enabled_plugins(
    *node, "/camera/image", {"image_transport/raw_pub", "image_transport/packed_pub"},
    "image_transport/raw");
  EXPECT_EQ(plugins, (std::vector<std::string>{"image_transport/packed_pub"}));
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter(
      "camera.image.disable_pub_plugins", std::vector<std::string>{"image_transport/packed"}))
    .successful);
}

TEST_F(FilterTest, BlacklistWinsAndDoesNotRewriteAllowlist)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("image.enable_pub_plugins", std::vector<std::string>{
      "image_transport/raw", "image_transport/packed", "image_transport/packed"}),
    rclcpp::Parameter("image.disable_pub_plugins", std::vector<std::string>{
      "image_transport/packed", "future_transport/not_installed"})});
  auto node = std::make_shared<rclcpp::Node>("filters", "/camera", options);
  EXPECT_TRUE(adapted_sensor_transport_core::enabled_plugins(
      *node, "/camera/image", {"image_transport/raw_pub", "image_transport/packed_pub"},
      "image_transport/raw").empty());
  EXPECT_EQ(node->get_parameter("image.enable_pub_plugins").as_string_array().size(), 3U);
}

TEST_F(FilterTest, UnknownAllowlistFails)
{
  auto node = std::make_shared<rclcpp::Node>("filters", rclcpp::NodeOptions().parameter_overrides({
    rclcpp::Parameter("image.enable_pub_plugins", std::vector<std::string>{"missing/plugin"})}));
  EXPECT_THROW(adapted_sensor_transport_core::enabled_plugins(
      *node, "/image", {}, "image_transport/raw"), std::invalid_argument);
}
