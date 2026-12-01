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

#include "stubs/controller_manager_stub.hpp"

// C++ system headers
#include <memory>
#include <utility>

namespace duatic::helpers::testing
{

ControllerManagerStub::ControllerManagerStub(std::map<std::string, std::string> initial_states)
  : rclcpp::Node("controller_manager"), states(std::move(initial_states))
{
  list_service_ = create_service<ListControllersMsg>(
      "~/list_controllers", [this](const std::shared_ptr<rmw_request_id_t>& header,
                                   const std::shared_ptr<ListControllersMsg::Request>& /*request*/) {
        ++list_requests;
        if (hold_list_requests) {
          held_list_requests_.push_back(header);
          return;
        }
        answer_list(header);
      });
  switch_service_ = create_service<SwitchControllerMsg>(
      "~/switch_controller", [this](const std::shared_ptr<SwitchControllerMsg::Request>& request,
                                    const std::shared_ptr<SwitchControllerMsg::Response>& response) {
        switches.push_back(*request);
        response->ok = switch_controllers(*request, response->message);
      });
}

void ControllerManagerStub::release_list_requests()
{
  for (const std::shared_ptr<rmw_request_id_t>& header : std::exchange(held_list_requests_, {})) {
    answer_list(header);
  }
}

void ControllerManagerStub::answer_list(const std::shared_ptr<rmw_request_id_t>& header)
{
  if (on_list) {
    on_list();
  }
  ListControllersMsg::Response response;
  for (const auto& [name, state] : states) {
    controller_manager_msgs::msg::ControllerState& controller = response.controller.emplace_back();
    controller.name = name;
    controller.state = state;
  }
  list_service_->send_response(*header, response);
}

bool ControllerManagerStub::switch_controllers(const SwitchControllerMsg::Request& request, std::string& message)
{
  if (switches_to_reject > 0) {
    --switches_to_reject;
    message = "rejected";
    return false;
  }
  std::map<std::string, std::string> next = states;
  for (const std::string& name : request.deactivate_controllers) {
    if (next.contains(name) && next[name] == "active") {
      next[name] = "inactive";
    } else {
      message = name + " is not active";
      return false;
    }
  }
  for (const std::string& name : request.activate_controllers) {
    if (next.contains(name) && next[name] == "inactive") {
      next[name] = "active";
    } else {
      message = name + " is not inactive";
      return false;
    }
  }
  states = std::move(next);
  return true;
}

}  // namespace duatic::helpers::testing
