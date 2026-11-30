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
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <exception>
#include <stdexcept>

#include "duatic_helper_msgs/msg/system_stats.hpp"
#include "duatic_system_stats/system_sampler.hpp"
#include "rclcpp/rclcpp.hpp"

namespace duatic::system_stats
{
namespace
{
inline constexpr std::int64_t kErrorThrottleMs = 10000;

std::size_t to_top_count(std::int64_t value)
{
  if (value < 0) {
    throw std::invalid_argument("top_processes must not be negative");
  }
  return static_cast<std::size_t>(value);
}
}  // namespace

/// @brief Publishes the load of the computer on system_stats once per period.
class SystemStatsNode : public rclcpp::Node
{
public:
  explicit SystemStatsNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
    : rclcpp::Node("system_stats", options)
    , sampler_(to_top_count(declare_parameter<std::int64_t>("top_processes", 5)))
    , publisher_(create_publisher<duatic_helper_msgs::msg::SystemStats>("system_stats", 10))
  {
    const double period_sec = declare_parameter<double>("period_sec", 1.0);
    if (!(period_sec > 0.0)) {
      throw std::invalid_argument("period_sec must be positive");
    }
    for (const std::string& source : sampler_.unavailable_sources()) {
      RCLCPP_ERROR(get_logger(), "Cannot read %s, its figures stay 0", source.c_str());
    }
    timer_ = create_wall_timer(std::chrono::duration<double>(period_sec), [this] { publish(); });
  }

private:
  /// @brief Publishes a sample. A failure is logged and the next period tries again.
  void publish()
  {
    try {
      sampler_.sample(msg_);
      msg_.header.stamp = now();
      publisher_->publish(msg_);
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), kErrorThrottleMs, "Cannot publish a sample: %s", e.what());
    } catch (...) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), kErrorThrottleMs, "Cannot publish a sample");
    }
  }

  SystemSampler sampler_;
  duatic_helper_msgs::msg::SystemStats msg_;
  rclcpp::Publisher<duatic_helper_msgs::msg::SystemStats>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace duatic::system_stats

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<duatic::system_stats::SystemStatsNode>());
  rclcpp::shutdown();
  return 0;
}
