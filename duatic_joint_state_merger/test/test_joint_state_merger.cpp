// Copyright 2026 Duatic AG
//
// Redistribution and use in source and binary forms, with or without modification, are permitted provided that
// the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice, this list of conditions, and
//    the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions, and
//    the following disclaimer in the documentation and/or other materials provided with the distribution.
//
// 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or
//    promote products derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED
// WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
// ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
// TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
// HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
// NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "duatic_joint_state_merger/joint_state_merger.hpp"

using duatic_joint_state_merger::JointStateMerger;
using sensor_msgs::msg::JointState;
using namespace std::chrono_literals;

namespace
{

class JointStateMergerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  /**
   * @brief Spins the executor until `done` holds or `timeout` passes.
   * @param done Checked between spins.
   * @param timeout How long to wait at most.
   * @return Whether `done` held in the end.
   */
  template <typename Done>
  bool spin_until(Done done, std::chrono::milliseconds timeout = 3000ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!done() && std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some(10ms);
    }
    return done();
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
};

}  // namespace

TEST_F(JointStateMergerTest, LateSubscriberGetsTheLastSet)
{
  auto merger = std::make_shared<JointStateMerger>(rclcpp::NodeOptions().parameter_overrides({ { "rate_hz", 100.0 } }));
  auto client = rclcpp::Node::make_shared("client");
  executor_.add_node(merger);
  executor_.add_node(client);

  auto source = client->create_publisher<JointState>("joint_states", 10);
  std::optional<JointState> live;
  auto live_sub = client->create_subscription<JointState>("joint_states_merged", 10,
                                                          [&live](const JointState& msg) { live = msg; });
  JointState msg;
  msg.name = { "hip_yaw" };
  msg.position = { 0.5 };
  ASSERT_TRUE(spin_until([&]() {
    if (source->get_subscription_count() > 0 && live_sub->get_publisher_count() > 0) {
      source->publish(msg);
    }
    return live.has_value();
  }));

  // Nothing new arrives, so the merger publishes nothing more: only the latch can deliver it
  std::optional<JointState> late;
  auto late_sub =
      client->create_subscription<JointState>("joint_states_merged", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
                                              [&late](const JointState& m) { late = m; });
  ASSERT_TRUE(spin_until([&]() { return late.has_value(); }));
  EXPECT_EQ(late->name, std::vector<std::string>{ "hip_yaw" });
  EXPECT_EQ(late->position, std::vector<double>{ 0.5 });
}
