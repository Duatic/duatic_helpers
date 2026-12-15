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
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "duatic_topic_buffer/topic_buffer.hpp"
#include "duatic_topic_buffer/topic_buffer_node.hpp"

using duatic::topic_buffer::Slice;
using duatic::topic_buffer::TopicBuffer;
using duatic::topic_buffer::TopicSlice;

namespace
{
constexpr std::int64_t kSecond = 1'000'000'000;

/// @brief A message of the given size, its content left empty.
std::shared_ptr<const rclcpp::SerializedMessage> message(std::size_t bytes = 10)
{
  return std::make_shared<const rclcpp::SerializedMessage>(bytes);
}

/// @brief The receive times of a topic's messages in a slice, empty when the slice lacks the topic.
std::vector<std::int64_t> times(const Slice& slice, const std::string& topic)
{
  std::vector<std::int64_t> result;
  for (const TopicSlice& held : slice.topics) {
    if (held.name == topic) {
      for (const auto& m : held.messages) {
        result.push_back(m.received_ns);
      }
    }
  }
  return result;
}

constexpr std::int64_t kAll = 100 * kSecond;
}  // namespace

TEST(TopicBuffer, DropsMessagesOlderThanTheWindow)
{
  TopicBuffer buffer(std::chrono::seconds(1), 1'000'000);
  buffer.add_topic("/a", "std_msgs/msg/String", false);
  buffer.add_topic("/quiet", "std_msgs/msg/String", false);
  buffer.add("/quiet", message(), 0);
  buffer.add("/a", message(), 0);
  buffer.add("/a", message(), kSecond / 2);
  buffer.add("/a", message(), 2 * kSecond);

  const Slice slice = buffer.slice({ "/a", "/quiet" }, 0, kAll);
  EXPECT_EQ(times(slice, "/a"), std::vector<std::int64_t>{ 2 * kSecond });
  EXPECT_TRUE(times(slice, "/quiet").empty());
  EXPECT_EQ(buffer.bytes(), 10U);
}

TEST(TopicBuffer, DropsTheOldestMessageOfAnyTopicOverMaxBytes)
{
  TopicBuffer buffer(std::chrono::seconds(60), 250);
  buffer.add_topic("/a", "std_msgs/msg/String", false);
  buffer.add_topic("/b", "std_msgs/msg/String", false);
  buffer.add("/a", message(100), 1);
  buffer.add("/b", message(100), 2);
  buffer.add("/a", message(100), 3);

  const Slice slice = buffer.slice({ "/a", "/b" }, 0, kAll);
  EXPECT_EQ(times(slice, "/a"), std::vector<std::int64_t>{ 3 });
  EXPECT_EQ(times(slice, "/b"), std::vector<std::int64_t>{ 2 });
  EXPECT_EQ(buffer.bytes(), 200U);
}

TEST(TopicBuffer, SliceKeepsTheWindowWithItsBounds)
{
  TopicBuffer buffer(std::chrono::seconds(60), 1'000'000);
  buffer.add_topic("/a", "std_msgs/msg/String", false);
  for (std::int64_t t = 1; t <= 5; ++t) {
    buffer.add("/a", message(), t * kSecond);
  }

  const Slice slice = buffer.slice({ "/a" }, 2 * kSecond, 4 * kSecond);
  EXPECT_EQ(times(slice, "/a"), (std::vector<std::int64_t>{ 2 * kSecond, 3 * kSecond, 4 * kSecond }));
  ASSERT_EQ(slice.topics.size(), 1U);
  EXPECT_EQ(slice.topics[0].type, "std_msgs/msg/String");
  EXPECT_FALSE(slice.topics[0].latched);
}

TEST(TopicBuffer, SliceSharesMessagesWithTheBuffer)
{
  TopicBuffer buffer(std::chrono::seconds(60), 1'000'000);
  buffer.add_topic("/a", "std_msgs/msg/String", false);
  const auto sent = message();
  buffer.add("/a", sent, 1);

  const Slice slice = buffer.slice({ "/a" }, 0, kAll);
  ASSERT_EQ(slice.topics.at(0).messages.size(), 1U);
  EXPECT_EQ(slice.topics[0].messages[0].data, sent);
}

TEST(TopicBuffer, KeepsTheNewestLatchedMessageOfEachPublisherWhateverItsAge)
{
  TopicBuffer buffer(std::chrono::seconds(1), 50);
  buffer.add_topic("/tf_static", "tf2_msgs/msg/TFMessage", true);
  buffer.add_topic("/a", "std_msgs/msg/String", false);
  buffer.add("/tf_static", message(100), 1, "first");
  buffer.add("/tf_static", message(100), 2, "second");
  buffer.add("/tf_static", message(100), 3, "first");
  buffer.add("/a", message(), 10 * kSecond);

  // Latched messages count neither against max_bytes nor the window, and a save always has them.
  EXPECT_EQ(buffer.bytes(), 10U);
  const Slice slice = buffer.slice({ "/a" }, 9 * kSecond, kAll);
  ASSERT_EQ(slice.topics.size(), 2U);
  EXPECT_EQ(times(slice, "/tf_static"), (std::vector<std::int64_t>{ 9 * kSecond, 9 * kSecond }));
  EXPECT_TRUE(slice.missing_topics.empty());
}

TEST(TopicBuffer, ReportsRequestedTopicsItDoesNotHold)
{
  TopicBuffer buffer(std::chrono::seconds(60), 1'000'000);
  buffer.add_topic("/a", "std_msgs/msg/String", false);
  buffer.add("/unknown", message(), 1);

  const Slice slice = buffer.slice({ "/a", "/unknown" }, 0, kAll);
  EXPECT_EQ(slice.missing_topics, std::vector<std::string>{ "/unknown" });
  ASSERT_EQ(slice.topics.size(), 1U);
  EXPECT_EQ(slice.topics[0].name, "/a");
  EXPECT_EQ(buffer.bytes(), 0U);
}

TEST(FolderName, KeepsOnlySafeCharacters)
{
  EXPECT_EQ(duatic::topic_buffer::folder_name("pick_up-2"), "pick_up-2");
  EXPECT_EQ(duatic::topic_buffer::folder_name("../a b"), "___a_b");
  EXPECT_EQ(duatic::topic_buffer::folder_name(""), "capture");
}
