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

#pragma once

#include <chrono>
#include <map>
#include <optional>
#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace duatic_joint_state_merger
{

/// Latest position, velocity and effort per joint name, across every publisher.
///
/// A joint state topic often has several publishers, each sending only its own joints, so
/// forwarding the latest message alone would hand a consumer a different subset every time.
class JointStateMerge
{
public:
  using Clock = std::chrono::steady_clock;

  /**
   * @brief Creates an empty merge.
   * @param stale How long a joint is kept after its last update before it is dropped.
   */
  explicit JointStateMerge(std::chrono::nanoseconds stale = std::chrono::seconds(2));

  /**
   * @brief Merges a message into the latest state per joint.
   * @param msg The joint state of one publisher. Names without a position are skipped.
   * @param now When it arrived, on the clock that decides staleness.
   * @param received When it arrived in ROS time, used as the merged stamp.
   */
  void update(const sensor_msgs::msg::JointState& msg, Clock::time_point now,
              const builtin_interfaces::msg::Time& received);

  /**
   * @brief Takes the merged state, dropping joints that have gone stale.
   * @param now The current time on the clock passed to update().
   * @return The merged state sorted by name and stamped with the newest arrival on one clock,
   *         rather than with the publishers' own stamps, or nothing if no message arrived
   *         since the last call.
   */
  std::optional<sensor_msgs::msg::JointState> take(Clock::time_point now);

private:
  struct Joint
  {
    double position;
    double velocity;
    double effort;
    Clock::time_point at;
  };

  std::chrono::nanoseconds stale_;
  std::map<std::string, Joint> joints_;
  bool fresh_ = false;
  builtin_interfaces::msg::Time received_;
};

}  // namespace duatic_joint_state_merger
