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

#include "duatic_helpers/async_controller_helper.hpp"

// C++ system headers
#include <algorithm>
#include <cassert>
#include <cmath>
#include <format>  // NOLINT(build/include_order)
#include <utility>

namespace duatic::helpers
{

std::string_view AsyncControllerHelper::state_of(const std::vector<ControllerStateMsg>& controllers,
                                                 const std::string_view name)
{
  const std::vector<ControllerStateMsg>::const_iterator it =
      std::ranges::find(controllers, name, &ControllerStateMsg::name);
  return it == controllers.end() ? std::string_view() : std::string_view(it->state);
}

AsyncControllerHelper::AsyncControllerHelper(NodeInterfaces node, const std::string& controller_manager)
  : node_base_(node.get<rclcpp::node_interfaces::NodeBaseInterface>())
  , node_timers_(node.get<rclcpp::node_interfaces::NodeTimersInterface>())
  , logger_(node.get<rclcpp::node_interfaces::NodeLoggingInterface>()->get_logger())
  , list_client_(rclcpp::create_client<ListControllersMsg>(
        node_base_, node.get<rclcpp::node_interfaces::NodeGraphInterface>(),
        node.get<rclcpp::node_interfaces::NodeServicesInterface>(), controller_manager + "/list_controllers"))
  , switch_client_(rclcpp::create_client<SwitchControllerMsg>(
        node_base_, node.get<rclcpp::node_interfaces::NodeGraphInterface>(),
        node.get<rclcpp::node_interfaces::NodeServicesInterface>(), controller_manager + "/switch_controller"))
{
}

void AsyncControllerHelper::list_controllers(OnListed on_listed)
{
  assert(on_listed);
  if (!list_client_->service_is_ready()) {
    on_listed(std::nullopt);
    return;
  }
  list_client_->async_send_request(
      std::make_shared<ListControllersMsg::Request>(),
      [on_listed = std::move(on_listed)](rclcpp::Client<ListControllersMsg>::SharedFuture future) {
        on_listed(std::move(future.get()->controller));
      });
}

void AsyncControllerHelper::switch_controller(std::vector<std::string> activate, std::vector<std::string> deactivate,
                                              OnSwitched on_switched, const std::int32_t strictness,
                                              const std::chrono::duration<double> timeout,
                                              const unsigned int number_of_retries)
{
  assert(on_switched);
  assert(std::isfinite(timeout.count()));
  if (!(timeout.count() > 0.0)) {
    const std::string message = std::format("Switch timeout must be positive, got {} s", timeout.count());
    RCLCPP_ERROR(logger_, "%s", message.c_str());
    on_switched(false, message);
    return;
  }
  try_switch(std::make_shared<SwitchAttempt>(SwitchAttempt{ .activate = std::move(activate),
                                                            .deactivate = std::move(deactivate),
                                                            .on_switched = std::move(on_switched),
                                                            .strictness = strictness,
                                                            .timeout = timeout,
                                                            .retries_left = number_of_retries }));
}

void AsyncControllerHelper::try_switch(std::shared_ptr<SwitchAttempt> attempt)
{
  // the states may change until the switch, e.g. by a controller deactivating itself, hence the retries
  list_controllers([this, attempt](std::optional<std::vector<ControllerStateMsg>> controllers) {
    // unavailability is checked at once, so retrying would not help
    if (!controllers || !switch_client_->service_is_ready()) {
      attempt->on_switched(false, "Controller manager not available");
      return;
    }
    std::shared_ptr<SwitchControllerMsg::Request> request = std::make_shared<SwitchControllerMsg::Request>();
    request->strictness = attempt->strictness;
    request->timeout = rclcpp::Duration::from_seconds(attempt->timeout.count());
    for (const std::string& name : attempt->activate) {
      const std::string_view state = state_of(*controllers, name);
      if (state.empty()) {
        if (attempt->retries_left > 0) {
          --attempt->retries_left;
          try_switch(attempt);
          return;
        }
        attempt->on_switched(false, "Cannot activate unknown controller " + name);
        return;
      }
      if (state != "active" || std::ranges::find(attempt->deactivate, name) != attempt->deactivate.end()) {
        request->activate_controllers.push_back(name);
      }
    }
    for (const std::string& name : attempt->deactivate) {
      if (state_of(*controllers, name) == "active") {
        request->deactivate_controllers.push_back(name);
      }
    }
    if (request->activate_controllers.empty() && request->deactivate_controllers.empty()) {
      attempt->on_switched(true, "");
      return;
    }
    switch_client_->async_send_request(
        std::move(request), [this, attempt](rclcpp::Client<SwitchControllerMsg>::SharedFuture future) {
          const SwitchControllerMsg::Response& response = *future.get();
          if (!response.ok && attempt->retries_left > 0) {
            --attempt->retries_left;
            try_switch(attempt);
            return;
          }
          attempt->on_switched(response.ok, response.ok ? "" : "Switching controllers failed: " + response.message);
        });
  });
}

void AsyncControllerHelper::wait_until_inactive(std::string controller, const std::chrono::duration<double> timeout,
                                                OnWaited on_waited, const std::chrono::duration<double> period)
{
  assert(on_waited);
  assert(std::isfinite(timeout.count()) && timeout.count() >= 0.0);
  assert(std::isfinite(period.count()));
  if (!(period.count() > 0.0)) {
    RCLCPP_ERROR(logger_, "Wait period must be positive, got %g s", period.count());
    on_waited(false);
    return;
  }
  cancel_wait();
  wait_controller_ = std::move(controller);
  on_waited_ = std::move(on_waited);
  wait_start_ = std::chrono::steady_clock::now();
  wait_timeout_ = timeout;
  poll_timer_ = rclcpp::create_wall_timer(
      period,
      [this]() {
        if (std::chrono::duration<double>(std::chrono::steady_clock::now() - wait_start_) > wait_timeout_) {
          finish_wait(false);
          return;
        }
        send_poll();
      },
      nullptr, node_base_.get(), node_timers_.get());
  send_poll();
}

void AsyncControllerHelper::cancel_wait()
{
  if (poll_request_id_) {
    list_client_->remove_pending_request(*poll_request_id_);
    poll_request_id_.reset();
  }
  poll_timer_.reset();
  on_waited_ = nullptr;
}

void AsyncControllerHelper::send_poll()
{
  if (poll_request_id_ || !list_client_->service_is_ready()) {
    return;
  }
  poll_request_id_ = list_client_
                         ->async_send_request(std::make_shared<ListControllersMsg::Request>(),
                                              [this](rclcpp::Client<ListControllersMsg>::SharedFuture future) {
                                                poll_request_id_.reset();
                                                if (state_of(future.get()->controller, wait_controller_) != "active") {
                                                  finish_wait(true);
                                                }
                                              })
                         .request_id;
}

void AsyncControllerHelper::finish_wait(const bool inactive)
{
  // reset first, so the callback may start a new wait
  const OnWaited on_waited = std::move(on_waited_);
  cancel_wait();
  on_waited(inactive);
}

}  // namespace duatic::helpers
