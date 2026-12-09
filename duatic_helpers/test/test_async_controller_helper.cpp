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

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "duatic_helpers/async_controller_helper.hpp"
#include "stubs/controller_manager_stub.hpp"

using namespace std::chrono_literals;
using duatic::helpers::AsyncControllerHelper;
using ControllerStateMsg = AsyncControllerHelper::ControllerStateMsg;
using duatic::helpers::testing::ControllerManagerStub;
using rclcpp_lifecycle::LifecycleNode;

namespace
{
// Drives the client node and the fake controller manager on one executor
class AsyncControllerHelperTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("async_controller_helper_test");
    client_ = std::make_unique<AsyncControllerHelper>(*node_);
    executor_.add_node(node_);
  }

  bool spin_until(const std::function<bool()>& done, const std::chrono::nanoseconds timeout = 5s)
  {
    const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + timeout;
    while (!done()) {
      if (std::chrono::steady_clock::now() > deadline) {
        return false;
      }
      executor_.spin_once(10ms);
    }
    return true;
  }

  // Switches and waits for the outcome.
  std::optional<bool> switch_controller(const std::vector<std::string>& activate,
                                        const std::vector<std::string>& deactivate, std::string& message,
                                        const std::uint8_t number_of_retries = 1)
  {
    std::optional<bool> switched;
    client_->switch_controller(
        activate, deactivate,
        [&switched, &message](const bool ok, const std::string& reason) {
          switched = ok;
          message = reason;
        },
        AsyncControllerHelper::SwitchControllerMsg::Request::STRICT, 1s, number_of_retries);
    EXPECT_TRUE(spin_until([&switched] { return switched.has_value(); }));
    return switched;
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<AsyncControllerHelper> client_;
};

// Adds a running controller manager
class AsyncControllerHelperWithManagerTest : public AsyncControllerHelperTest
{
protected:
  void SetUp() override
  {
    AsyncControllerHelperTest::SetUp();
    controller_manager_ = std::make_shared<ControllerManagerStub>(
        std::map<std::string, std::string>{ { "a", "active" }, { "b", "active" }, { "c", "inactive" } });
    executor_.add_node(controller_manager_);
    // an empty switch succeeds once both clients see the controller manager
    std::string message;
    ASSERT_TRUE(spin_until([this, &message] { return switch_controller({}, {}, message) == true; }));
  }

  std::shared_ptr<ControllerManagerStub> controller_manager_;
};
}  // namespace

TEST_F(AsyncControllerHelperTest, ListsNothingWithoutControllerManager)
{
  std::optional<bool> available;
  client_->list_controllers([&available](std::optional<std::vector<ControllerStateMsg>> controllers) {
    available = controllers.has_value();
  });
  EXPECT_EQ(available, false);  // called back at once, unavailable

  std::string message;
  EXPECT_EQ(switch_controller({ "a" }, {}, message), false);
  EXPECT_EQ(message, "Controller manager not available");
}

TEST_F(AsyncControllerHelperWithManagerTest, ListsControllers)
{
  std::optional<std::vector<ControllerStateMsg>> listed;
  client_->list_controllers(
      [&listed](std::optional<std::vector<ControllerStateMsg>> controllers) { listed = std::move(controllers); });
  ASSERT_TRUE(spin_until([&listed] { return listed.has_value(); }));
  ASSERT_EQ(listed->size(), 3U);
  EXPECT_EQ((*listed)[0].name, "a");
  EXPECT_EQ((*listed)[0].state, "active");
  EXPECT_EQ((*listed)[2].name, "c");
  EXPECT_EQ((*listed)[2].state, "inactive");
}

TEST_F(AsyncControllerHelperWithManagerTest, SwitchRestartsInBothAndSkipsNoOps)
{
  std::string message;
  // a is active and only activated, b is restarted, c is inactive and only deactivated
  ASSERT_EQ(switch_controller({ "a", "b" }, { "b", "c" }, message), true);
  EXPECT_EQ(message, "");
  ASSERT_EQ(controller_manager_->switches.size(), 1U);
  EXPECT_EQ(controller_manager_->switches[0].activate_controllers, std::vector<std::string>{ "b" });
  EXPECT_EQ(controller_manager_->switches[0].deactivate_controllers, std::vector<std::string>{ "b" });
  EXPECT_EQ(controller_manager_->switches[0].strictness, AsyncControllerHelper::SwitchControllerMsg::Request::STRICT);
  EXPECT_EQ(rclcpp::Duration(controller_manager_->switches[0].timeout), rclcpp::Duration(1s));

  ASSERT_EQ(switch_controller({ "c" }, { "a" }, message), true);
  EXPECT_EQ(controller_manager_->states["a"], "inactive");
  EXPECT_EQ(controller_manager_->states["c"], "active");
}

TEST_F(AsyncControllerHelperWithManagerTest, SwitchOnlyActivatesInactiveInBoth)
{
  std::string message;
  ASSERT_EQ(switch_controller({ "c" }, { "c" }, message), true);
  ASSERT_EQ(controller_manager_->switches.size(), 1U);
  EXPECT_EQ(controller_manager_->switches[0].activate_controllers, std::vector<std::string>{ "c" });
  EXPECT_TRUE(controller_manager_->switches[0].deactivate_controllers.empty());
}

TEST_F(AsyncControllerHelperWithManagerTest, SwitchSucceedsWithoutCallWhenNothingToSwitch)
{
  std::string message;
  ASSERT_EQ(switch_controller({ "a" }, { "c" }, message), true);
  EXPECT_TRUE(controller_manager_->switches.empty());
}

TEST_F(AsyncControllerHelperWithManagerTest, SwitchFailsToActivateUnknown)
{
  std::string message;
  EXPECT_EQ(switch_controller({ "c", "unknown" }, {}, message), false);
  EXPECT_EQ(message, "Cannot activate unknown controller unknown");
  EXPECT_TRUE(controller_manager_->switches.empty());
}

TEST_F(AsyncControllerHelperWithManagerTest, SwitchSkipsDeactivatingUnknown)
{
  std::string message;
  EXPECT_EQ(switch_controller({}, { "unknown" }, message), true);
  EXPECT_TRUE(controller_manager_->switches.empty());
}

TEST_F(AsyncControllerHelperWithManagerTest, SwitchUsesGivenStrictnessAndTimeout)
{
  std::optional<bool> switched;
  client_->switch_controller(
      { "c" }, {}, [&switched](const bool ok, const std::string& /*message*/) { switched = ok; },
      AsyncControllerHelper::SwitchControllerMsg::Request::BEST_EFFORT, 2500ms);
  ASSERT_TRUE(spin_until([&switched] { return switched.has_value(); }));
  EXPECT_TRUE(*switched);
  ASSERT_EQ(controller_manager_->switches.size(), 1U);
  EXPECT_EQ(controller_manager_->switches[0].strictness,
            AsyncControllerHelper::SwitchControllerMsg::Request::BEST_EFFORT);
  EXPECT_EQ(rclcpp::Duration(controller_manager_->switches[0].timeout), rclcpp::Duration(2500ms));
}

TEST_F(AsyncControllerHelperWithManagerTest, SwitchFailsAtOnceOnNonPositiveTimeout)
{
  std::optional<std::string> message;
  client_->switch_controller(
      { "c" }, {}, [&message](const bool /*ok*/, const std::string& reason) { message = reason; },
      AsyncControllerHelper::SwitchControllerMsg::Request::STRICT, 0s);
  ASSERT_TRUE(message.has_value());
  EXPECT_EQ(*message, "Switch timeout must be positive, got 0 s");
  EXPECT_TRUE(controller_manager_->switches.empty());
}

TEST_F(AsyncControllerHelperWithManagerTest, SwitchRetriesGivenTimes)
{
  std::string message;
  controller_manager_->switches_to_reject = 1;
  EXPECT_EQ(switch_controller({ "c" }, {}, message), true);  // one retry by default
  EXPECT_EQ(controller_manager_->switches.size(), 2U);

  controller_manager_->switches_to_reject = 1;
  EXPECT_EQ(switch_controller({}, { "c" }, message, 0), false);
  EXPECT_EQ(message, "Switching controllers failed: rejected");
  EXPECT_EQ(controller_manager_->switches.size(), 3U);

  controller_manager_->switches_to_reject = 2;
  EXPECT_EQ(switch_controller({}, { "c" }, message, 2), true);
  EXPECT_EQ(controller_manager_->switches.size(), 6U);
}

TEST_F(AsyncControllerHelperWithManagerTest, SwitchRetrySeesNewlyLoadedController)
{
  int lists = 0;
  controller_manager_->on_list = [this, &lists] {
    if (++lists == 2) {
      controller_manager_->states["d"] = "inactive";
    }
  };
  std::string message;
  EXPECT_EQ(switch_controller({ "d" }, {}, message), true);
  EXPECT_EQ(controller_manager_->states["d"], "active");
}

TEST_F(AsyncControllerHelperWithManagerTest, WaitsUntilInactive)
{
  int lists = 0;
  controller_manager_->on_list = [this, &lists] {
    if (++lists == 3) {
      controller_manager_->states["a"] = "inactive";
    }
  };
  std::optional<bool> inactive;
  client_->wait_until_inactive("a", 5s, [&inactive](const bool result) { inactive = result; }, 10ms);
  ASSERT_TRUE(spin_until([&inactive] { return inactive.has_value(); }));
  EXPECT_TRUE(*inactive);
}

TEST_F(AsyncControllerHelperWithManagerTest, WaitPollsAtOnce)
{
  controller_manager_->states["a"] = "inactive";
  std::optional<bool> inactive;
  client_->wait_until_inactive("a", 60s, [&inactive](const bool result) { inactive = result; }, 30s);
  EXPECT_FALSE(inactive.has_value());
  ASSERT_TRUE(spin_until([&inactive] { return inactive.has_value(); }));
  EXPECT_TRUE(*inactive);
}

TEST_F(AsyncControllerHelperTest, WaitFailsAtOnceOnNonPositivePeriod)
{
  std::optional<bool> inactive;
  client_->wait_until_inactive("a", 1s, [&inactive](const bool result) { inactive = result; }, 0s);
  ASSERT_TRUE(inactive.has_value());
  EXPECT_FALSE(*inactive);
}

TEST_F(AsyncControllerHelperWithManagerTest, WaitTreatsUnknownAsInactive)
{
  std::optional<bool> inactive;
  client_->wait_until_inactive("unknown", 5s, [&inactive](const bool result) { inactive = result; }, 10ms);
  ASSERT_TRUE(spin_until([&inactive] { return inactive.has_value(); }));
  EXPECT_TRUE(*inactive);
}

TEST_F(AsyncControllerHelperWithManagerTest, WaitTimesOut)
{
  std::optional<bool> inactive;
  client_->wait_until_inactive("a", 200ms, [&inactive](const bool result) { inactive = result; }, 10ms);
  ASSERT_TRUE(spin_until([&inactive] { return inactive.has_value(); }));
  EXPECT_FALSE(*inactive);
}

TEST_F(AsyncControllerHelperTest, WaitTimesOutWithoutControllerManager)
{
  std::optional<bool> inactive;
  client_->wait_until_inactive("a", 200ms, [&inactive](const bool result) { inactive = result; }, 10ms);
  ASSERT_TRUE(spin_until([&inactive] { return inactive.has_value(); }));
  EXPECT_FALSE(*inactive);
}

TEST_F(AsyncControllerHelperWithManagerTest, WaitReplacesRunningWait)
{
  bool first_called = false;
  std::optional<bool> second;
  client_->wait_until_inactive("a", 5s, [&first_called](const bool /*inactive*/) { first_called = true; }, 10ms);
  client_->wait_until_inactive("c", 5s, [&second](const bool result) { second = result; }, 10ms);
  ASSERT_TRUE(spin_until([&second] { return second.has_value(); }));
  EXPECT_TRUE(*second);
  EXPECT_FALSE(first_called);
}

TEST_F(AsyncControllerHelperWithManagerTest, CancelledWaitNeverCallsBack)
{
  controller_manager_->states["a"] = "inactive";
  bool called = false;
  client_->wait_until_inactive("a", 200ms, [&called](const bool /*inactive*/) { called = true; }, 10ms);
  client_->cancel_wait();
  EXPECT_FALSE(spin_until([&called] { return called; }, 500ms));
}

TEST_F(AsyncControllerHelperWithManagerTest, WaitSkipsPollsWhileOneIsPending)
{
  controller_manager_->hold_list_requests = true;
  controller_manager_->list_requests = 0;
  std::optional<bool> inactive;
  client_->wait_until_inactive("a", 5s, [&inactive](const bool result) { inactive = result; }, 10ms);
  EXPECT_FALSE(spin_until([&inactive] { return inactive.has_value(); }, 200ms));
  EXPECT_EQ(controller_manager_->list_requests, 1U);

  controller_manager_->states["a"] = "inactive";
  controller_manager_->hold_list_requests = false;
  controller_manager_->release_list_requests();
  ASSERT_TRUE(spin_until([&inactive] { return inactive.has_value(); }));
  EXPECT_TRUE(*inactive);
}

TEST_F(AsyncControllerHelperWithManagerTest, CancelledWaitDropsPendingPoll)
{
  controller_manager_->hold_list_requests = true;
  controller_manager_->list_requests = 0;
  controller_manager_->states["a"] = "inactive";
  bool called = false;
  client_->wait_until_inactive("a", 5s, [&called](const bool /*inactive*/) { called = true; }, 10ms);
  ASSERT_TRUE(spin_until([this] { return controller_manager_->list_requests == 1U; }));
  client_->cancel_wait();
  controller_manager_->release_list_requests();
  EXPECT_FALSE(spin_until([&called] { return called; }, 300ms));
}

TEST_F(AsyncControllerHelperWithManagerTest, WaitRestartsFromItsCallback)
{
  controller_manager_->states["a"] = "inactive";
  controller_manager_->states["b"] = "inactive";
  std::optional<bool> second;
  client_->wait_until_inactive(
      "a", 5s,
      [this, &second](const bool /*inactive*/) {
        client_->wait_until_inactive("b", 5s, [&second](const bool result) { second = result; }, 10ms);
      },
      10ms);
  ASSERT_TRUE(spin_until([&second] { return second.has_value(); }));
  EXPECT_TRUE(*second);
}

TEST_F(AsyncControllerHelperTest, WorksWithLifecycleNode)
{
  const LifecycleNode::SharedPtr node = std::make_shared<LifecycleNode>("lifecycle_test");
  AsyncControllerHelper helper(*node);
  std::optional<bool> available;
  helper.list_controllers([&available](std::optional<std::vector<ControllerStateMsg>> controllers) {
    available = controllers.has_value();
  });
  EXPECT_EQ(available, false);  // called back at once, unavailable
}
