/*
 * Copyright 2026 Duatic AG
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 * disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 * following disclaimer in the documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 * products derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

// C++ system headers
#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

// ROS
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <rclcpp/rclcpp.hpp>

namespace duatic::helpers::testing
{

/// @brief Controller manager stand-in for tests, always switching strictly.
class ControllerManagerStub : public rclcpp::Node
{
public:
  using ListControllersMsg = controller_manager_msgs::srv::ListControllers;
  using SwitchControllerMsg = controller_manager_msgs::srv::SwitchController;

  /// @brief Serves the controllers @p initial_states, as name to state, at /controller_manager.
  explicit ControllerManagerStub(std::map<std::string, std::string> initial_states);

  /// @brief Answers the held list requests.
  void release_list_requests();

  /// @brief Controller states by name.
  std::map<std::string, std::string> states;
  /// @brief Called on each list answer, e.g. to change states.
  std::function<void()> on_list;
  /// @brief Holds list requests until released, if set.
  bool hold_list_requests = false;
  /// @brief Number of received list requests.
  std::size_t list_requests = 0;
  /// @brief Number of next switches to reject.
  std::size_t switches_to_reject = 0;
  /// @brief Received switch requests, oldest first.
  std::vector<SwitchControllerMsg::Request> switches;

private:
  void answer_list(const std::shared_ptr<rmw_request_id_t>& header);
  bool switch_controllers(const SwitchControllerMsg::Request& request, std::string& message);

  std::vector<std::shared_ptr<rmw_request_id_t>> held_list_requests_;

  rclcpp::Service<ListControllersMsg>::SharedPtr list_service_;
  rclcpp::Service<SwitchControllerMsg>::SharedPtr switch_service_;
};

}  // namespace duatic::helpers::testing
