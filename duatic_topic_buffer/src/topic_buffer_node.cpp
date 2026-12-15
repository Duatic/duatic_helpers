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

#include "duatic_topic_buffer/topic_buffer_node.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rosbag2_storage/topic_metadata.hpp"

namespace duatic::topic_buffer
{
namespace
{
using SaveBag = duatic_helper_msgs::srv::SaveBag;
using namespace std::chrono_literals;

inline constexpr auto kDiscoveryPeriod = 1s;
// Messages the middleware holds for a subscription until the callback takes them.
inline constexpr std::size_t kQueueDepth = 100;

/// @brief The current time on the system clock, the one receive times are stamped on.
std::int64_t system_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch())
      .count();
}

/// @brief The local time with microseconds, as duatic_monitoring names its session directories.
std::string timestamp(std::int64_t now_ns)
{
  const std::time_t seconds = static_cast<std::time_t>(now_ns / 1'000'000'000);
  std::tm local{};
  localtime_r(&seconds, &local);
  char text[40];
  const std::size_t length = std::strftime(text, sizeof(text), "%Y-%m-%d_%H-%M-%S", &local);
  return std::string(text, length) + "-" + std::to_string(1'000'000 + (now_ns / 1000) % 1'000'000).substr(1);
}

/// @brief Writes the messages of a slice to a new mcap bag, oldest first.
/// @param uri The bag's directory, which must not exist yet.
/// @param slice The topics and their messages.
/// @return How many messages were written.
std::size_t write_bag(const std::filesystem::path& uri, const Slice& slice)
{
  rosbag2_storage::StorageOptions storage;
  storage.uri = uri.string();
  storage.storage_id = "mcap";
  rosbag2_cpp::Writer writer;
  writer.open(storage);

  std::vector<std::tuple<std::int64_t, const TopicSlice*, const BufferedMessage*>> order;
  for (const TopicSlice& topic : slice.topics) {
    rosbag2_storage::TopicMetadata metadata;
    metadata.name = topic.name;
    metadata.type = topic.type;
    metadata.serialization_format = "cdr";
    if (topic.latched) {
      // So that a bag played back hands these messages to a late subscriber too.
      metadata.offered_qos_profiles.push_back(
          rclcpp::QoS(std::max<std::size_t>(topic.messages.size(), 1U)).reliable().transient_local());
    }
    writer.create_topic(metadata);
    for (const BufferedMessage& message : topic.messages) {
      order.emplace_back(message.received_ns, &topic, &message);
    }
  }
  std::stable_sort(order.begin(), order.end(),
                   [](const auto& a, const auto& b) { return std::get<0>(a) < std::get<0>(b); });
  for (const auto& [time, topic, message] : order) {
    writer.write(message->data, topic->name, topic->type, time, time);
  }
  writer.close();
  return order.size();
}
}  // namespace

std::string folder_name(const std::string& name)
{
  std::string safe = name;
  std::replace_if(
      safe.begin(), safe.end(),
      [](char c) { return !((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-'); },
      '_');
  return safe.empty() ? "capture" : safe;
}

TopicBufferNode::TopicBufferNode(const rclcpp::NodeOptions& options)
  : rclcpp::Node("topic_buffer", options)
  , buffer_(std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double>(declare_parameter<double>("duration_sec", 60.0))),
            static_cast<std::size_t>(declare_parameter<std::int64_t>("max_bytes", 1'000'000'000)))
{
  const std::string session_dir = declare_parameter<std::string>("session_dir", "");
  if (session_dir.empty()) {
    throw std::invalid_argument("The session_dir parameter is required");
  }
  captures_dir_ = std::filesystem::path(session_dir) / "skills";
  for (const std::string& topic : declare_parameter<std::vector<std::string>>("topics", std::vector<std::string>{})) {
    unsubscribed_.push_back(get_node_topics_interface()->resolve_topic_name(topic));
  }
  if (unsubscribed_.empty()) {
    RCLCPP_WARN(get_logger(), "No topics configured, every save will be empty");
  }

  save_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  save_service_ = create_service<SaveBag>(
      "~/save_bag",
      [this](const std::shared_ptr<SaveBag::Request> request, std::shared_ptr<SaveBag::Response> response) {
        save(request, response);
      },
      rclcpp::ServicesQoS(), save_group_);
  discovery_timer_ = create_wall_timer(kDiscoveryPeriod, [this] { subscribe_published_topics(); });
  subscribe_published_topics();
}

void TopicBufferNode::subscribe_published_topics()
{
  std::erase_if(unsubscribed_, [this](const std::string& topic) {
    const std::vector<rclcpp::TopicEndpointInfo> publishers = get_publishers_info_by_topic(topic);
    if (publishers.empty()) {
      return false;
    }
    // Latched only when every publisher is: a transient local subscription matches no other publisher.
    const bool latched = std::all_of(publishers.begin(), publishers.end(), [](const rclcpp::TopicEndpointInfo& info) {
      return info.qos_profile().durability() == rclcpp::DurabilityPolicy::TransientLocal;
    });
    // Best effort matches every publisher, including those that appear later.
    rclcpp::QoS qos(kQueueDepth);
    if (latched) {
      qos.reliable().transient_local();
    } else {
      qos.best_effort();
    }

    const std::string& type = publishers.front().topic_type();
    buffer_.add_topic(topic, type, latched);
    subscriptions_.push_back(create_generic_subscription(
        topic, type, qos,
        [this, topic, latched](std::shared_ptr<const rclcpp::SerializedMessage> message,
                               const rclcpp::MessageInfo& info) {
          const rmw_message_info_t& rmw_info = info.get_rmw_message_info();
          const std::int64_t received_ns =
              rmw_info.received_timestamp > 0 ? rmw_info.received_timestamp : system_now_ns();
          buffer_.add(topic, std::move(message), received_ns,
                      latched ? std::string(reinterpret_cast<const char*>(rmw_info.publisher_gid.data),
                                            sizeof(rmw_info.publisher_gid.data)) :
                                std::string());
        }));
    RCLCPP_INFO(get_logger(), "Buffering %s (%s%s)", topic.c_str(), type.c_str(), latched ? ", latched" : "");
    return true;
  });
  if (unsubscribed_.empty()) {
    discovery_timer_->cancel();
  }
}

void TopicBufferNode::save(const std::shared_ptr<SaveBag::Request> request, std::shared_ptr<SaveBag::Response> response)
{
  const std::int64_t now_ns = system_now_ns();
  const std::int64_t start_ns = rclcpp::Time(request->start).nanoseconds();
  const std::int64_t requested_end_ns = rclcpp::Time(request->end).nanoseconds();
  const std::int64_t end_ns = requested_end_ns > 0 ? requested_end_ns : now_ns;
  const Slice slice = buffer_.slice(request->topics, start_ns, end_ns);
  response->missing_topics = slice.missing_topics;

  const std::filesystem::path capture = captures_dir_ / (timestamp(now_ns) + "_" + folder_name(request->name));
  try {
    std::filesystem::create_directories(capture);
    if (!request->metadata_json.empty()) {
      std::ofstream inputs(capture / "inputs.json");
      inputs << request->metadata_json << '\n';
      inputs.close();
      if (!inputs) {
        throw std::runtime_error("cannot write inputs.json");
      }
    }
    const std::size_t written = write_bag(capture / "bag", slice);
    response->success = true;
    response->path = capture.string();
    response->message = "Wrote " + std::to_string(written) + " messages of " + std::to_string(slice.topics.size()) +
                        " topics to " + response->path;
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
  } catch (const std::exception& e) {
    response->message = "Cannot write " + capture.string() + ": " + e.what();
    RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
  }
}
}  // namespace duatic::topic_buffer
