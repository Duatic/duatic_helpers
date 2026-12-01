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

#include "duatic_joint_state_merger/joint_state_merge.hpp"

namespace duatic_joint_state_merger
{

JointStateMerge::JointStateMerge(std::chrono::nanoseconds stale) : stale_(stale)
{
}

void JointStateMerge::update(const sensor_msgs::msg::JointState& msg, Clock::time_point now,
                             const builtin_interfaces::msg::Time& received)
{
  for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
    // A publisher may leave velocity or effort empty, which reads as 0
    const double velocity = i < msg.velocity.size() ? msg.velocity[i] : 0.0;
    const double effort = i < msg.effort.size() ? msg.effort[i] : 0.0;
    joints_[msg.name[i]] = Joint{ msg.position[i], velocity, effort, now };
  }
  fresh_ = true;
  received_ = received;
}

std::optional<sensor_msgs::msg::JointState> JointStateMerge::take(Clock::time_point now)
{
  if (!fresh_) {
    return std::nullopt;
  }
  fresh_ = false;
  sensor_msgs::msg::JointState out;
  out.header.stamp = received_;
  for (auto it = joints_.begin(); it != joints_.end();) {
    if (now - it->second.at > stale_) {
      it = joints_.erase(it);
      continue;
    }
    out.name.push_back(it->first);
    out.position.push_back(it->second.position);
    out.velocity.push_back(it->second.velocity);
    out.effort.push_back(it->second.effort);
    ++it;
  }
  return out;
}

}  // namespace duatic_joint_state_merger
