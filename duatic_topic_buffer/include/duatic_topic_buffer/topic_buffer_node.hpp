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

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "duatic_helper_msgs/srv/save_bag.hpp"
#include "duatic_topic_buffer/topic_buffer.hpp"
#include "rclcpp/rclcpp.hpp"

namespace duatic::topic_buffer
{
/// @brief Turns a name into one safe for a directory: letters, digits, '-' and '_' only.
std::string folder_name(const std::string& name);

/// @brief Buffers the configured topics and writes a slice of them to a bag on ~/save_bag.
///
/// A topic is subscribed once a publisher shows its type. Saves run on a callback group of their
/// own, so the subscriptions keep receiving while a bag is written, given an executor with more
/// than one thread.
class TopicBufferNode : public rclcpp::Node
{
public:
  /// @brief Reads the parameters and starts looking for the configured topics.
  explicit TopicBufferNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
  /// @brief Subscribes to each configured topic that has a publisher by now.
  void subscribe_published_topics();

  /// @brief Writes the requested slice and the metadata into a new capture folder.
  void save(const std::shared_ptr<duatic_helper_msgs::srv::SaveBag::Request> request,
            std::shared_ptr<duatic_helper_msgs::srv::SaveBag::Response> response);

  TopicBuffer buffer_;
  std::filesystem::path captures_dir_;
  std::vector<std::string> unsubscribed_;
  std::vector<rclcpp::GenericSubscription::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr discovery_timer_;
  rclcpp::CallbackGroup::SharedPtr save_group_;
  rclcpp::Service<duatic_helper_msgs::srv::SaveBag>::SharedPtr save_service_;
};
}  // namespace duatic::topic_buffer
