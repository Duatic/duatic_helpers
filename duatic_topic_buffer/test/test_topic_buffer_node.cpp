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
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "duatic_helper_msgs/srv/save_bag.hpp"
#include "duatic_topic_buffer/topic_buffer_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "std_msgs/msg/string.hpp"

using duatic_helper_msgs::srv::SaveBag;
using namespace std::chrono_literals;

namespace
{
/// @brief Waits until a condition holds or a few seconds pass, and returns whether it holds.
template <typename Condition>
bool wait_for(Condition condition)
{
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (!condition() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(10ms);
  }
  return condition();
}

/// @brief Reads a bag and returns the text of its std_msgs/String messages per topic, oldest first.
std::map<std::string, std::vector<std::string>> read_texts(const std::string& uri)
{
  rosbag2_cpp::Reader reader;
  reader.open(uri);
  rclcpp::Serialization<std_msgs::msg::String> serialization;
  std::map<std::string, std::vector<std::string>> texts;
  while (reader.has_next()) {
    const auto message = reader.read_next();
    const rclcpp::SerializedMessage serialized(*message->serialized_data);
    std_msgs::msg::String text;
    serialization.deserialize_message(&serialized, &text);
    texts[message->topic_name].push_back(text.data);
  }
  return texts;
}

/// @brief A topic_buffer node, a publisher node and an executor spinning both, torn down in order.
class TopicBufferNodeTest : public ::testing::Test
{
protected:
  /// @brief Starts the nodes with a fresh session directory.
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    session_dir_ = std::filesystem::temp_directory_path() / ("topic_buffer_test_" + std::to_string(::getpid()));
    std::filesystem::remove_all(session_dir_);
    rclcpp::NodeOptions options;
    options.parameter_overrides({ { "session_dir", session_dir_.string() },
                                  { "topics", std::vector<std::string>{ "/test/chatter", "/test/latched" } } });
    buffer_node_ = std::make_shared<duatic::topic_buffer::TopicBufferNode>(options);
    peer_ = std::make_shared<rclcpp::Node>("peer");
    executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
    executor_->add_node(buffer_node_);
    executor_->add_node(peer_);
    spinner_ = std::thread([this] { executor_->spin(); });
  }

  /// @brief Stops spinning and removes the session directory.
  void TearDown() override
  {
    executor_->cancel();
    spinner_.join();
    executor_.reset();
    buffer_node_.reset();
    peer_.reset();
    rclcpp::shutdown();
    std::filesystem::remove_all(session_dir_);
  }

  std::filesystem::path session_dir_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::shared_ptr<duatic::topic_buffer::TopicBufferNode> buffer_node_;
  rclcpp::Node::SharedPtr peer_;
  std::thread spinner_;
};
}  // namespace

TEST_F(TopicBufferNodeTest, SavesTheWindowAndTheLatchedTopicsToABag)
{
  const auto chatter = peer_->create_publisher<std_msgs::msg::String>("/test/chatter", 10);
  const auto latched =
      peer_->create_publisher<std_msgs::msg::String>("/test/latched", rclcpp::QoS(1).transient_local());
  std_msgs::msg::String text;
  text.data = "static";
  latched->publish(text);
  ASSERT_TRUE(wait_for([&] { return chatter->get_subscription_count() == 1U; }));
  ASSERT_TRUE(wait_for([&] { return latched->get_subscription_count() == 1U; }));

  text.data = "before";
  chatter->publish(text);
  std::this_thread::sleep_for(100ms);
  const auto start = std::chrono::system_clock::now();
  for (const char* during : { "one", "two", "three" }) {
    text.data = during;
    chatter->publish(text);
  }
  std::this_thread::sleep_for(100ms);

  const auto client = peer_->create_client<SaveBag>("/topic_buffer/save_bag");
  ASSERT_TRUE(client->wait_for_service(5s));
  auto request = std::make_shared<SaveBag::Request>();
  request->topics = { "/test/chatter", "/test/unbuffered" };
  const auto start_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(start.time_since_epoch()).count();
  request->start.sec = static_cast<std::int32_t>(start_ns / 1'000'000'000);
  request->start.nanosec = static_cast<std::uint32_t>(start_ns % 1'000'000'000);
  request->name = "demo/skill";
  request->metadata_json = R"({"skill_id": "demo"})";
  auto future = client->async_send_request(request);
  ASSERT_EQ(future.wait_for(10s), std::future_status::ready);
  const auto response = future.get();

  ASSERT_TRUE(response->success) << response->message;
  EXPECT_EQ(response->missing_topics, std::vector<std::string>{ "/test/unbuffered" });
  const std::filesystem::path capture(response->path);
  EXPECT_EQ(capture.parent_path(), session_dir_ / "skills");
  EXPECT_TRUE(capture.filename().string().ends_with("_demo_skill"));

  std::ifstream inputs(capture / "inputs.json");
  std::stringstream metadata;
  metadata << inputs.rdbuf();
  EXPECT_EQ(metadata.str(), "{\"skill_id\": \"demo\"}\n");

  // The messages written share their data with the buffer, which still holds them afterwards.
  const std::map<std::string, std::vector<std::string>> expected{ { "/test/chatter", { "one", "two", "three" } },
                                                                  { "/test/latched", { "static" } } };
  EXPECT_EQ(read_texts((capture / "bag").string()), expected);
  auto again = client->async_send_request(request);
  ASSERT_EQ(again.wait_for(10s), std::future_status::ready);
  const auto second = again.get();
  ASSERT_TRUE(second->success) << second->message;
  EXPECT_EQ(read_texts((std::filesystem::path(second->path) / "bag").string()), expected);
}
