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
#include <string>
#include <vector>

#include "duatic_joint_state_merger/joint_state_merge.hpp"

using duatic_joint_state_merger::JointStateMerge;
using namespace std::chrono_literals;

namespace
{

/**
 * @brief Builds a joint state message as one publisher would send it.
 * @param names The joint names.
 * @param positions One position per name, or fewer to leave names without one.
 * @param velocities Empty to leave velocity out.
 * @param efforts Empty to leave effort out.
 * @return The message.
 */
sensor_msgs::msg::JointState msg(const std::vector<std::string>& names, const std::vector<double>& positions,
                                 const std::vector<double>& velocities = {}, const std::vector<double>& efforts = {})
{
  sensor_msgs::msg::JointState m;
  m.name = names;
  m.position = positions;
  m.velocity = velocities;
  m.effort = efforts;
  return m;
}

/**
 * @brief Builds a ROS time.
 * @param sec Whole seconds.
 * @param nanosec Nanoseconds on top.
 * @return The time.
 */
builtin_interfaces::msg::Time stamp(int32_t sec = 0, uint32_t nanosec = 0)
{
  builtin_interfaces::msg::Time t;
  t.sec = sec;
  t.nanosec = nanosec;
  return t;
}

const JointStateMerge::Clock::time_point t0{};

}  // namespace

TEST(JointStateMerge, NothingReceivedGivesNothing)
{
  JointStateMerge merge;
  EXPECT_FALSE(merge.take(t0).has_value());
}

TEST(JointStateMerge, TwoPublishersArriveAsOneSet)
{
  JointStateMerge merge;
  merge.update(msg({ "hip_yaw", "hip_pitch" }, { 0.1, 0.2 }, { 1.0, 2.0 }, { 3.0, 4.0 }), t0, stamp());
  merge.update(msg({ "head_roll" }, { 0.5 }), t0 + 10ms, stamp());
  const auto out = merge.take(t0 + 20ms);
  ASSERT_TRUE(out.has_value());
  EXPECT_EQ(out->name, (std::vector<std::string>{ "head_roll", "hip_pitch", "hip_yaw" }));
  EXPECT_EQ(out->position, (std::vector<double>{ 0.5, 0.2, 0.1 }));
  EXPECT_EQ(out->velocity, (std::vector<double>{ 0.0, 2.0, 1.0 }));
  EXPECT_EQ(out->effort, (std::vector<double>{ 0.0, 4.0, 3.0 }));
}

TEST(JointStateMerge, LaterMessageWinsPerJoint)
{
  JointStateMerge merge;
  merge.update(msg({ "head_yaw", "head_pitch" }, { 0.1, 0.2 }), t0, stamp());
  merge.update(msg({ "head_yaw" }, { 0.3 }), t0 + 10ms, stamp());
  EXPECT_EQ(merge.take(t0 + 20ms)->position, (std::vector<double>{ 0.2, 0.3 }));
}

TEST(JointStateMerge, OnlyFreshDataIsForwarded)
{
  JointStateMerge merge;
  merge.update(msg({ "hip_yaw" }, { 0.1 }), t0, stamp());
  EXPECT_TRUE(merge.take(t0 + 10ms).has_value());
  EXPECT_FALSE(merge.take(t0 + 20ms).has_value());
}

TEST(JointStateMerge, SilentPublisherDropsOut)
{
  JointStateMerge merge(1s);
  merge.update(msg({ "head_roll" }, { 0.0 }), t0, stamp());
  merge.update(msg({ "hip_yaw" }, { 0.1 }), t0 + 2s, stamp());
  EXPECT_EQ(merge.take(t0 + 2s)->name, (std::vector<std::string>{ "hip_yaw" }));
}

TEST(JointStateMerge, StampedWithTheNewestArrival)
{
  JointStateMerge merge;
  merge.update(msg({ "hip_yaw" }, { 0.1 }), t0, stamp(7, 10'000'000));
  merge.update(msg({ "head_roll" }, { 0.2 }), t0 + 10ms, stamp(7, 20'000'000));
  const auto out = merge.take(t0 + 20ms);
  EXPECT_EQ(out->header.stamp.sec, 7);
  EXPECT_EQ(out->header.stamp.nanosec, 20'000'000u);
}

TEST(JointStateMerge, NamesWithoutPositionsAreSkipped)
{
  JointStateMerge merge;
  merge.update(msg({ "hip_yaw", "hip_pitch" }, { 0.1 }), t0, stamp());
  EXPECT_EQ(merge.take(t0)->name, (std::vector<std::string>{ "hip_yaw" }));
}
