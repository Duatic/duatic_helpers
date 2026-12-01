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

/// @brief Names of commonly used controllers.
namespace controller_names
{
inline constexpr const char* gravity_compensation = "gravity_compensation_controller";
/// @note Deactivates itself once all brakes are released.
inline constexpr const char* brake_release = "brake_release_controller";
inline constexpr const char* freedrive = "freedrive_controller";
}  // namespace controller_names

/**
 * @brief Asynchronous client of a controller manager.
 * @note Not thread-safe: call it from the node's default callback group.
 */
class AsyncControllerHelper
{
public:
  using ControllerStateMsg = controller_manager_msgs::msg::ControllerState;
  using ListControllersMsg = controller_manager_msgs::srv::ListControllers;
  using SwitchControllerMsg = controller_manager_msgs::srv::SwitchController;
  using NodeInterfaces = rclcpp::node_interfaces::NodeInterfaces<
      rclcpp::node_interfaces::NodeBaseInterface, rclcpp::node_interfaces::NodeGraphInterface,
      rclcpp::node_interfaces::NodeServicesInterface, rclcpp::node_interfaces::NodeTimersInterface>;
  /// @brief Receives the loaded controllers; nullopt if the controller manager is unavailable.
  using OnListed = std::function<void(std::optional<std::vector<ControllerStateMsg>>)>;
  /// @brief Receives whether the switch succeeded and why not.
  using OnSwitched = std::function<void(bool, const std::string&)>;
  /// @brief Receives whether the controller became inactive in time.
  using OnWaited = std::function<void(bool)>;

  /**
   * @brief Client of @p controller_manager, resolved in @p node's namespace.
   * @note Calls right after construction may find the controller manager not yet discovered.
   */
  explicit AsyncControllerHelper(NodeInterfaces node, const std::string& controller_manager = "controller_manager");

  // callbacks capture this
  AsyncControllerHelper(const AsyncControllerHelper&) = delete;
  AsyncControllerHelper& operator=(const AsyncControllerHelper&) = delete;
  AsyncControllerHelper(AsyncControllerHelper&&) = delete;
  AsyncControllerHelper& operator=(AsyncControllerHelper&&) = delete;
  ~AsyncControllerHelper() = default;

  /**
   * @brief Lists the loaded controllers.
   * @note Calls back at once if the controller manager is unavailable, never if it stops while the call is pending.
   */
  void list_controllers(OnListed on_listed);

  /**
   * @brief Activates @p activate and deactivates @p deactivate with @p strictness; retries once on failure.
   * @note Restarts active controllers in both; skips activating active and deactivating inactive or unknown ones.
   * Calls back like list_controllers.
   */
  void switch_controller(std::vector<std::string> activate, std::vector<std::string> deactivate, OnSwitched on_switched,
                         std::int32_t strictness = SwitchControllerMsg::Request::STRICT);

  /**
   * @brief Polls every @p period until @p controller is inactive or @p timeout passed.
   * @note Replaces a running wait without calling it back. An unavailable controller manager counts as active.
   * @p timeout must be finite and non-negative, @p period positive.
   */
  void wait_until_inactive(std::string controller, std::chrono::duration<double> timeout, OnWaited on_waited,
                           std::chrono::duration<double> period = std::chrono::duration<double>(0.1));

  /// @brief Ends a running wait without calling back.
  void cancel_wait();

private:
  /// @brief Whether controller @p name is in @p controllers and active.
  [[nodiscard]] static bool is_active(const std::vector<ControllerStateMsg>& controllers, std::string_view name);

  /// @brief Switches like switch_controller; retries once with fresh states if @p retry.
  void try_switch(std::vector<std::string> activate, std::vector<std::string> deactivate, OnSwitched on_switched,
                  std::int32_t strictness, bool retry);
  void poll();
  void finish_wait(bool inactive);

  std::shared_ptr<rclcpp::node_interfaces::NodeBaseInterface> node_base_;
  std::shared_ptr<rclcpp::node_interfaces::NodeTimersInterface> node_timers_;
  rclcpp::Client<ListControllersMsg>::SharedPtr list_client_;
  rclcpp::Client<SwitchControllerMsg>::SharedPtr switch_client_;
  const std::shared_ptr<ListControllersMsg::Request> list_request_ = std::make_shared<ListControllersMsg::Request>();

  // running wait
  rclcpp::TimerBase::SharedPtr poll_timer_;  // set while waiting
  std::string wait_controller_;
  OnWaited on_waited_;
  std::chrono::steady_clock::time_point wait_deadline_;
  std::optional<std::int64_t> poll_request_id_;  // set while a poll is pending
};

}  // namespace duatic::helpers
