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
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "rclcpp/serialized_message.hpp"

namespace duatic::topic_buffer
{
/// @brief A message as it arrived, shared with the subscription that received it rather than copied.
struct BufferedMessage
{
  std::shared_ptr<const rclcpp::SerializedMessage> data;
  std::int64_t received_ns{ 0 };  ///< Receive time on the system clock.
};

/// @brief The messages of one topic that a save writes.
struct TopicSlice
{
  std::string name;
  std::string type;
  bool latched{ false };
  std::vector<BufferedMessage> messages;
};

/// @brief What a save writes, and the requested topics the buffer does not hold.
struct Slice
{
  std::vector<TopicSlice> topics;
  std::vector<std::string> missing_topics;
};

/// @brief The recent messages of a set of topics, kept in memory within an age and a size limit.
///
/// A latched topic keeps the newest message of each publisher, whatever its age and outside the
/// size limit, the way a late subscriber to it would receive them. Every other topic keeps the
/// messages of the last window, and the oldest message of all goes first while the total is over
/// the limit. Safe to use from several threads.
class TopicBuffer
{
public:
  /// @brief Creates an empty buffer.
  /// @param window How old a message may get before it is dropped.
  /// @param max_bytes The most the messages of topics that are not latched may take together.
  TopicBuffer(std::chrono::nanoseconds window, std::size_t max_bytes);

  /// @brief Starts holding a topic. A topic added again keeps its messages and first settings.
  void add_topic(const std::string& name, const std::string& type, bool latched);

  /// @brief Holds a message of a topic added before, and drops what falls out of the limits.
  /// @param topic The topic's name, as given to add_topic().
  /// @param message The message, shared rather than copied.
  /// @param received_ns Its receive time on the system clock, also taken as the current time.
  /// @param publisher Identifies the publisher, which tells the messages of a latched topic apart.
  void add(const std::string& topic, std::shared_ptr<const rclcpp::SerializedMessage> message, std::int64_t received_ns,
           const std::string& publisher = {});

  /// @brief Picks the messages a save writes.
  /// @param topics The requested topics. Every latched topic held is added to them.
  /// @param start_ns Earliest receive time of a message that is not latched.
  /// @param end_ns Latest receive time of a message.
  /// @return The messages per topic, oldest first, and the requested topics not held. The receive
  ///         time of a latched message is raised to start_ns, so a bag played back does not wait
  ///         for the gap before the window.
  Slice slice(const std::vector<std::string>& topics, std::int64_t start_ns, std::int64_t end_ns) const;

  /// @brief The size of the messages within the limit, those of latched topics left out.
  std::size_t bytes() const;

private:
  /// @brief One topic and its messages.
  struct Topic
  {
    std::string type;
    bool latched{ false };
    std::deque<BufferedMessage> messages;           ///< Oldest first, for a topic that is not latched.
    std::map<std::string, BufferedMessage> latest;  ///< Newest per publisher, for a latched topic.
  };

  /// @brief Drops the messages older than the window and then the oldest while over max_bytes.
  void evict(std::int64_t now_ns);

  /// @brief Drops the oldest message of a topic and takes it off the total.
  void pop_front(Topic& topic);

  const std::int64_t window_ns_;
  const std::size_t max_bytes_;
  mutable std::mutex mutex_;
  std::unordered_map<std::string, Topic> topics_;
  std::size_t bytes_{ 0 };
};
}  // namespace duatic::topic_buffer
