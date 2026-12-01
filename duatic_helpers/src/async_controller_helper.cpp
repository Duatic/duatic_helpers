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
#include <utility>

namespace duatic::helpers
{

bool AsyncControllerHelper::is_active(const std::vector<ControllerStateMsg>& controllers, const std::string_view name)
{
  return std::ranges::any_of(controllers, [name](const ControllerStateMsg& controller) {
    return controller.name == name && controller.state == "active";
  });
}

AsyncControllerHelper::AsyncControllerHelper(NodeInterfaces node, const std::string& controller_manager)
  : node_base_(node.get<rclcpp::node_interfaces::NodeBaseInterface>())
  , node_timers_(node.get<rclcpp::node_interfaces::NodeTimersInterface>())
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
  if (!list_client_->service_is_ready()) {
    on_listed(std::nullopt);
    return;
  }
  list_client_->async_send_request(
      list_request_, [on_listed = std::move(on_listed)](rclcpp::Client<ListControllersMsg>::SharedFuture future) {
        on_listed(std::move(future.get()->controller));
      });
}

void AsyncControllerHelper::switch_controller(std::vector<std::string> activate, std::vector<std::string> deactivate,
                                              OnSwitched on_switched, const std::int32_t strictness)
{
  try_switch(std::move(activate), std::move(deactivate), std::move(on_switched), strictness, true);
}

void AsyncControllerHelper::try_switch(std::vector<std::string> activate, std::vector<std::string> deactivate,
                                       OnSwitched on_switched, const std::int32_t strictness, const bool retry)
{
  // the states may change until the switch, e.g. by a controller deactivating itself, hence the retry
  list_controllers([this, activate = std::move(activate), deactivate = std::move(deactivate),
                    on_switched = std::move(on_switched), strictness,
                    retry](const std::optional<std::vector<ControllerStateMsg>>& controllers) mutable {
    if (!controllers || !switch_client_->service_is_ready()) {
      on_switched(false, "Controller manager not available");
      return;
    }
    std::shared_ptr<SwitchControllerMsg::Request> request = std::make_shared<SwitchControllerMsg::Request>();
    request->strictness = strictness;
    for (const std::string& name : deactivate) {
      if (is_active(*controllers, name)) {
        request->deactivate_controllers.push_back(name);
      }
    }
    for (const std::string& name : activate) {
      if (!is_active(*controllers, name) || std::ranges::find(deactivate, name) != deactivate.end()) {
        request->activate_controllers.push_back(name);
      }
    }
    if (request->activate_controllers.empty() && request->deactivate_controllers.empty()) {
      on_switched(true, "");
      return;
    }
    switch_client_->async_send_request(
        std::move(request),
        [this, activate = std::move(activate), deactivate = std::move(deactivate), on_switched = std::move(on_switched),
         strictness, retry](rclcpp::Client<SwitchControllerMsg>::SharedFuture future) {
          const SwitchControllerMsg::Response& response = *future.get();
          if (!response.ok && retry) {
            try_switch(activate, deactivate, on_switched, strictness, false);
            return;
          }
          on_switched(response.ok, response.ok ? "" : "Switching controllers failed: " + response.message);
        });
  });
}

void AsyncControllerHelper::wait_until_inactive(std::string controller, const std::chrono::duration<double> timeout,
                                                OnWaited on_waited, const std::chrono::duration<double> period)
{
  // larger timeouts overflow the deadline
  assert(timeout >= std::chrono::duration<double>::zero() &&
         timeout < std::chrono::duration<double>(std::chrono::steady_clock::duration::max() / 2));
  assert(period > std::chrono::duration<double>::zero());
  cancel_wait();
  wait_controller_ = std::move(controller);
  on_waited_ = std::move(on_waited);
  wait_deadline_ =
      std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(timeout);
  poll_timer_ = rclcpp::create_wall_timer(period, [this]() { poll(); }, nullptr, node_base_.get(), node_timers_.get());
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

void AsyncControllerHelper::poll()
{
  if (std::chrono::steady_clock::now() > wait_deadline_) {
    finish_wait(false);
    return;
  }
  if (poll_request_id_ || !list_client_->service_is_ready()) {
    return;
  }
  poll_request_id_ = list_client_
                         ->async_send_request(list_request_,
                                              [this](rclcpp::Client<ListControllersMsg>::SharedFuture future) {
                                                poll_request_id_.reset();
                                                if (!is_active(future.get()->controller, wait_controller_)) {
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
