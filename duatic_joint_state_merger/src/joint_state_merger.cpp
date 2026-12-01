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

#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "duatic_joint_state_merger/joint_state_merge.hpp"

namespace duatic_joint_state_merger
{

/// `joint_states`, merged across publishers, on `joint_states_merged` at `rate_hz`. Both topics
/// are meant to be remapped.
class JointStateMerger : public rclcpp::Node
{
public:
  explicit JointStateMerger(const rclcpp::NodeOptions& options)
    : Node("joint_state_merger", options)
    , merge_(std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(declare_parameter("stale_s", 1.0))))
  {
    const double rate_hz = declare_parameter("rate_hz", 50.0);
    // Deep enough that a slow publisher is not always displaced by a 1 kHz one
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", qos,
        [this](const sensor_msgs::msg::JointState& msg) { merge_.update(msg, JointStateMerge::Clock::now(), now()); });
    pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states_merged", 10);
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz), [this]() {
      if (auto merged = merge_.take(JointStateMerge::Clock::now())) {
        pub_->publish(*merged);
      }
    });
  }

private:
  JointStateMerge merge_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace duatic_joint_state_merger

RCLCPP_COMPONENTS_REGISTER_NODE(duatic_joint_state_merger::JointStateMerger)
