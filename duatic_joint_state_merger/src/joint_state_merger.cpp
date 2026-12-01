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

#include "duatic_joint_state_merger/joint_state_merger.hpp"

#include <chrono>

#include <rclcpp_components/register_node_macro.hpp>

namespace duatic_joint_state_merger
{

JointStateMerger::JointStateMerger(const rclcpp::NodeOptions& options)
  : Node("joint_state_merger", options)
  , merge_(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(declare_parameter("stale_s", 2.0))))
{
  const double rate_hz = declare_parameter("rate_hz", 50.0);
  // Deep enough that a slow publisher is not always displaced by a 1 kHz one
  const auto in_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
  sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", in_qos,
      [this](const sensor_msgs::msg::JointState& msg) { merge_.update(msg, JointStateMerge::Clock::now(), now()); });
  // Latched: one read of the current set needs no wait for the next tick
  pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states_merged",
                                                        rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz), [this]() {
    if (auto merged = merge_.take(JointStateMerge::Clock::now())) {
      pub_->publish(*merged);
    }
  });
}

}  // namespace duatic_joint_state_merger

RCLCPP_COMPONENTS_REGISTER_NODE(duatic_joint_state_merger::JointStateMerger)
