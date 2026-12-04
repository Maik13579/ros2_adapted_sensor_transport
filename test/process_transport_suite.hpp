// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef ADAPTED_SENSOR_TRANSPORT_TEST__PROCESS_TRANSPORT_SUITE_HPP_
#define ADAPTED_SENSOR_TRANSPORT_TEST__PROCESS_TRANSPORT_SUITE_HPP_

#include "raw_peer_protocol.hpp"

TEST_F(TransportTest, SeparateProcessNativeRoundTrip)
{
  int received = 0;
  bool peer_ready = false;
  auto pub = api::create_publisher<Adapted>(node, topic, qos);
  auto sub = api::create_subscription<Adapted>(node, topic + "/reply", qos,
      [&](const Custom & message) {
        if (message.message.header.frame_id == kPeerReadyFrame) {
          peer_ready = true;
          return;
        }
        EXPECT_EQ(message.message.data, make_message().data); ++received;
      });
  const pid_t child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    execl(RAW_PEER_PATH, RAW_PEER_PATH, topic.c_str(), static_cast<char *>(nullptr));
    _exit(127);
  }
  // Match events alone do not prove that both DDS data paths are ready. Retry
  // separate probes, then send the measured frame exactly once after a reply.
  auto next_probe = std::chrono::steady_clock::now();
  const bool ready = wait([&] {
        const auto now = std::chrono::steady_clock::now();
        const bool matched = pub->get_subscription_count() > 0 && sub->get_publisher_count() > 0;
        if (!peer_ready && now >= next_probe && matched) {
          auto probe = frame();
          probe->message.header.frame_id = kPeerReadyFrame;
          pub->publish(std::move(probe));
          next_probe = now + std::chrono::milliseconds(50);
        }
        return peer_ready;
    });
  bool delivered = false;
  if (ready) {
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
  EXPECT_TRUE(ready) << "DDS readiness round trip failed";
  EXPECT_TRUE(delivered);
  EXPECT_EQ(received, 1);
  EXPECT_TRUE(exited);
  EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0) << "peer status=" << status;
}

#endif  // ADAPTED_SENSOR_TRANSPORT_TEST__PROCESS_TRANSPORT_SUITE_HPP_
