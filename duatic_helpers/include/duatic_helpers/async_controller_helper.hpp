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
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

// ROS
#include <controller_manager_msgs/msg/controller_state.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <rclcpp/node_interfaces/node_interfaces.hpp>
#include <rclcpp/rclcpp.hpp>

namespace duatic::helpers
{

/**
 * @brief Asynchronous client of a controller manager.
 * @pre Used and destroyed in the node's default callback group; callbacks are not empty.
 * @note Unknown controllers count as inactive and cannot be activated.
 */
class AsyncControllerHelper
{
public:
  using ControllerStateMsg = controller_manager_msgs::msg::ControllerState;
  using ListControllersMsg = controller_manager_msgs::srv::ListControllers;
  using SwitchControllerMsg = controller_manager_msgs::srv::SwitchController;
  using StrictnessT = decltype(SwitchControllerMsg::Request::strictness);
  using NodeInterfaces = rclcpp::node_interfaces::NodeInterfaces<
      rclcpp::node_interfaces::NodeBaseInterface, rclcpp::node_interfaces::NodeGraphInterface,
      rclcpp::node_interfaces::NodeLoggingInterface, rclcpp::node_interfaces::NodeServicesInterface,
      rclcpp::node_interfaces::NodeTimersInterface>;
  /// @brief Receives the loaded controllers; nullopt if the controller manager is unavailable.
  using OnListed = std::function<void(std::optional<std::vector<ControllerStateMsg>>)>;
  /// @brief Receives whether the switch succeeded and why not.
  using OnSwitched = std::function<void(bool, const std::string&)>;
  /// @brief Receives whether the controller became inactive in time.
  using OnWaited = std::function<void(bool)>;

  /**
   * @brief Creates the clients of a controller manager.
   * @param node Node to resolve @p controller_manager in.
   * @param controller_manager Name of the controller manager.
   * @note Calls right after construction may find the controller manager not yet discovered.
   */
  explicit AsyncControllerHelper(NodeInterfaces node, const std::string& controller_manager = "controller_manager");

  // callbacks capture this
  AsyncControllerHelper(const AsyncControllerHelper&) = delete;
  AsyncControllerHelper& operator=(const AsyncControllerHelper&) = delete;

  /**
   * @brief Lists the loaded controllers.
   * @param on_listed Receives the controllers.
   * @note Calls back at once if the controller manager is unavailable, never if it stops while the call is pending.
   */
  void list_controllers(OnListed on_listed);

  /**
   * @brief Activates and deactivates controllers, restarting those in both; retries on failure.
   * @param activate Controllers to activate.
   * @param deactivate Controllers to deactivate.
   * @param on_switched Receives the outcome.
   * @param strictness Strictness of the request.
   * @param timeout Switch timeout per attempt; a non-positive one fails at once.
   * @param number_of_retries Attempts after the first failed one.
   * @pre @p activate and @p deactivate hold unique names; @p timeout is finite.
   * @note Fails at once without controller manager; never calls back if it stops while the call is pending.
   */
  void switch_controller(std::vector<std::string> activate, std::vector<std::string> deactivate, OnSwitched on_switched,
                         StrictnessT strictness = SwitchControllerMsg::Request::STRICT,
                         std::chrono::duration<double> timeout = std::chrono::seconds(1),
                         std::uint8_t number_of_retries = 1);

  /**
   * @brief Polls until a controller is inactive or the timeout passed.
   * @param controller Controller to wait for.
   * @param timeout Time to give up after, checked at each poll.
   * @param on_waited Receives the outcome.
   * @param period Poll period; a non-positive one fails at once.
   * @pre @p timeout is finite and non-negative; @p period is finite.
   * @note Replaces a running wait silently; an unavailable controller manager counts as active.
   */
  void wait_until_inactive(std::string controller, std::chrono::duration<double> timeout, OnWaited on_waited,
                           std::chrono::duration<double> period = std::chrono::milliseconds(100));

  /// @brief Ends a running wait without calling back.
  void cancel_wait();

private:
  using RequestIdT = decltype(rclcpp::Client<ListControllersMsg>::FutureAndRequestId::request_id);

  /**
   * @brief Finds the state of a controller.
   * @param controllers Loaded controllers.
   * @param name Name of the controller.
   * @return Its state; empty if unknown.
   */
  [[nodiscard]] static std::string_view state_of(const std::vector<ControllerStateMsg>& controllers,
                                                 std::string_view name);

  struct SwitchAttempt
  {
    std::vector<std::string> activate;
    std::vector<std::string> deactivate;
    OnSwitched on_switched;
    StrictnessT strictness;
    std::chrono::duration<double> timeout;
    std::uint8_t retries_left;
  };

  void try_switch(std::shared_ptr<SwitchAttempt> attempt);
  void send_poll();
  void finish_wait(bool inactive);

  std::shared_ptr<rclcpp::node_interfaces::NodeBaseInterface> node_base_;
  std::shared_ptr<rclcpp::node_interfaces::NodeTimersInterface> node_timers_;
  rclcpp::Logger logger_;
  rclcpp::Client<ListControllersMsg>::SharedPtr list_client_;
  rclcpp::Client<SwitchControllerMsg>::SharedPtr switch_client_;

  // running wait
  rclcpp::TimerBase::SharedPtr poll_timer_;  // set while waiting
  std::string wait_controller_;
  OnWaited on_waited_;
  std::chrono::steady_clock::time_point wait_start_;
  std::chrono::duration<double> wait_timeout_{};
  std::optional<RequestIdT> poll_request_id_;  // set while a poll is pending
};

}  // namespace duatic::helpers
