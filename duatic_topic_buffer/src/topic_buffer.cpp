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

#include "duatic_topic_buffer/topic_buffer.hpp"

#include <algorithm>
#include <iterator>
#include <set>
#include <utility>

namespace duatic::topic_buffer
{
namespace
{
/// @brief The memory a message holds, as counted against the size limit.
std::size_t message_bytes(const rclcpp::SerializedMessage& message)
{
  return message.capacity();
}
}  // namespace

TopicBuffer::TopicBuffer(std::chrono::nanoseconds window, std::size_t max_bytes)
  : window_ns_(window.count()), max_bytes_(max_bytes)
{
}

void TopicBuffer::add_topic(const std::string& name, const std::string& type, bool latched)
{
  const std::lock_guard lock(mutex_);
  topics_.try_emplace(name, Topic{ type, latched, {}, {} });
}

void TopicBuffer::add(const std::string& topic, std::shared_ptr<const rclcpp::SerializedMessage> message,
                      std::int64_t received_ns, const std::string& publisher)
{
  const std::lock_guard lock(mutex_);
  const auto it = topics_.find(topic);
  if (it == topics_.end()) {
    return;
  }
  Topic& held = it->second;
  if (held.latched) {
    held.latest.insert_or_assign(publisher, BufferedMessage{ std::move(message), received_ns });
    return;
  }
  bytes_ += message_bytes(*message);
  held.messages.push_back(BufferedMessage{ std::move(message), received_ns });
  evict(received_ns);
}

void TopicBuffer::pop_front(Topic& topic)
{
  bytes_ -= message_bytes(*topic.messages.front().data);
  topic.messages.pop_front();
}

void TopicBuffer::evict(std::int64_t now_ns)
{
  const std::int64_t oldest_kept_ns = now_ns - window_ns_;
  for (auto& [name, topic] : topics_) {
    while (!topic.messages.empty() && topic.messages.front().received_ns < oldest_kept_ns) {
      pop_front(topic);
    }
  }
  while (bytes_ > max_bytes_) {
    Topic* oldest = nullptr;
    for (auto& [name, topic] : topics_) {
      if (!topic.messages.empty() &&
          (oldest == nullptr || topic.messages.front().received_ns < oldest->messages.front().received_ns)) {
        oldest = &topic;
      }
    }
    pop_front(*oldest);
  }
}

Slice TopicBuffer::slice(const std::vector<std::string>& topics, std::int64_t start_ns, std::int64_t end_ns) const
{
  const std::lock_guard lock(mutex_);
  std::set<std::string> names;
  Slice slice;
  for (const std::string& name : topics) {
    if (topics_.count(name) == 0U) {
      slice.missing_topics.push_back(name);
    } else {
      names.insert(name);
    }
  }
  for (const auto& [name, topic] : topics_) {
    if (topic.latched) {
      names.insert(name);
    }
  }

  for (const std::string& name : names) {
    const Topic& topic = topics_.at(name);
    TopicSlice& out = slice.topics.emplace_back(TopicSlice{ name, topic.type, topic.latched, {} });
    if (topic.latched) {
      for (const auto& [publisher, message] : topic.latest) {
        if (message.received_ns <= end_ns) {
          out.messages.push_back(BufferedMessage{ message.data, std::max(message.received_ns, start_ns) });
        }
      }
      continue;
    }
    std::copy_if(topic.messages.begin(), topic.messages.end(), std::back_inserter(out.messages),
                 [&](const BufferedMessage& message) {
                   return message.received_ns >= start_ns && message.received_ns <= end_ns;
                 });
  }
  return slice;
}

std::size_t TopicBuffer::bytes() const
{
  const std::lock_guard lock(mutex_);
  return bytes_;
}
}  // namespace duatic::topic_buffer
