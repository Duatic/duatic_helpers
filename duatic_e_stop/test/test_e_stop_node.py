"""Tests for the gamepad emergency stop.

The controller manager is replaced by an in-process fake, and the node's clock by one the test
sets, so joy messages and watchdog ticks can be fed at chosen times without spinning.
"""

import pytest
import rclpy
from controller_manager_msgs.msg import (
    ControllerManagerActivity,
    ControllerState,
    NamedLifecycleState,
)
from controller_manager_msgs.srv import ListControllers, SwitchController
from lifecycle_msgs.msg import State
from rclpy.clock import ClockType
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import Joy

from duatic_e_stop.e_stop_node import EmergencyStopNode

E_STOP = 9
FREEZE = "freeze_controller"
FREEZE_ARM = "freeze_controller_arm"


class FakeControllerManager:
    """Holds the states of the freeze controllers and records every switch request."""

    def __init__(self):
        self.states = {FREEZE: "inactive"}
        self.refused = set()  # controllers that cannot be activated
        self.available = True
        self.switch_requests = []
        self.on_change = None

    def publish(self):
        """Publishes the states, as the controller manager does on every change."""
        self.on_change(
            ControllerManagerActivity(
                controllers=[
                    NamedLifecycleState(name=name, state=State(label=label))
                    for name, label in self.states.items()
                ]
            )
        )

    def release_elsewhere(self, *names):
        """Deactivates freeze controllers as another client does, the web interface for example."""
        for name in names:
            self.states[name] = "inactive"
        self.publish()

    def list_controllers(self, _request):
        response = ListControllers.Response()
        for name, state in self.states.items():
            response.controller.append(ControllerState(name=name, state=state))
        return response

    def switch_controller(self, request):
        self.switch_requests.append(request)
        before = dict(self.states)
        for name in request.activate_controllers:
            if name in self.states and name not in self.refused:
                self.states[name] = "active"
        for name in request.deactivate_controllers:
            self.states[name] = "inactive"
        # A switch that changes no state publishes nothing
        if self.states != before:
            self.publish()
        return SwitchController.Response(ok=True)


class FakeClient:
    """Offers no blocking call, since a joy message that arrives meanwhile can be lost."""

    def __init__(self, cm, handler):
        self.cm = cm
        self.handler = handler

    def service_is_ready(self):
        return self.cm.available

    def call_async(self, request):
        future = Future()
        future.set_result(self.handler(request))
        return future


class FakeClock:
    def __init__(self):
        self.seconds = 100.0

    def now(self):
        return Time(nanoseconds=int(self.seconds * 1e9))


@pytest.fixture(scope="module", autouse=True)
def ros():
    # Keeps the node under test away from any controller manager or gamepad already running.
    rclpy.init(args=["--ros-args", "-r", "__ns:=/e_stop_node_test"])
    yield
    rclpy.shutdown()


@pytest.fixture
def cm():
    return FakeControllerManager()


@pytest.fixture
def clock():
    return FakeClock()


@pytest.fixture
def node(cm, clock):
    e_stop = EmergencyStopNode()
    e_stop.steady_clock = clock
    e_stop.list_controllers_client = FakeClient(cm, cm.list_controllers)
    e_stop.switch_controller_client = FakeClient(cm, cm.switch_controller)
    cm.on_change = e_stop.activity_callback
    e_stop.update_freeze_controllers_status()
    yield e_stop
    e_stop.destroy_node()


def joy(node, clock, at, pressed):
    """Feed one joy message at time `at` with the e-stop button pressed or not."""
    clock.seconds = 100.0 + at
    buttons = [0] * 12
    buttons[E_STOP] = int(pressed)
    node.joy_callback(Joy(buttons=buttons))


def tick(node, clock, at):
    """Run one watchdog tick at time `at`."""
    clock.seconds = 100.0 + at
    node.control_loop()


def stream(node, clock, start, end, pressed):
    """Joy messages every 0.1 s from start to end, as a gamepad publishing at 10 Hz would."""
    t = start
    while t <= end + 1e-9:
        joy(node, clock, t, pressed)
        t += 0.1


def freezes(cm, name=FREEZE):
    return [r for r in cm.switch_requests if name in r.activate_controllers]


def releases(cm):
    return [r for r in cm.switch_requests if r.deactivate_controllers]


def status_update(node, clock, at):
    """Run one status update at time `at`."""
    clock.seconds = 100.0 + at
    node.update_freeze_controllers_status()


def freeze_is_on(node, cm, clock):
    """Freezes 10 s before the first press of a test, which the gamepad is connected for."""
    cm.states[FREEZE] = "active"
    status_update(node, clock, -10.0)
    stream(node, clock, -0.5, -0.1, False)


def test_a_tap_freezes(node, cm, clock):
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.01, False)

    assert len(freezes(cm)) == 1


def test_a_gap_over_the_timeout_freezes_when_the_next_message_arrives(node, cm, clock):
    joy(node, clock, 0.0, False)
    joy(node, clock, 1.05, False)

    assert len(freezes(cm)) == 1


def test_silence_freezes_on_the_watchdog_tick(node, cm, clock):
    joy(node, clock, 0.0, False)
    tick(node, clock, 0.9)
    assert freezes(cm) == []
    tick(node, clock, 1.1)

    assert len(freezes(cm)) == 1


def test_holding_three_seconds_releases_a_freeze_that_was_on(node, cm, clock):
    freeze_is_on(node, cm, clock)
    stream(node, clock, 0.0, 2.9, True)
    assert releases(cm) == []
    stream(node, clock, 3.0, 3.2, True)

    assert len(releases(cm)) == 1


def test_a_press_held_across_a_disconnect_never_releases(node, cm, clock):
    freeze_is_on(node, cm, clock)
    stream(node, clock, 0.0, 0.5, True)
    stream(node, clock, 2.0, 6.0, True)

    assert releases(cm) == []
    assert len(freezes(cm)) == 3


def test_after_a_disconnect_a_new_press_and_hold_releases(node, cm, clock):
    freeze_is_on(node, cm, clock)
    stream(node, clock, 0.0, 0.5, True)
    stream(node, clock, 2.0, 2.5, True)
    stream(node, clock, 2.6, 3.0, False)
    stream(node, clock, 3.1, 6.5, True)

    assert len(releases(cm)) == 1


def test_a_press_during_a_controller_manager_outage_is_retried(node, cm, clock):
    cm.available = False
    joy(node, clock, 0.0, True)
    assert cm.switch_requests == []
    cm.available = True
    joy(node, clock, 0.01, True)

    assert len(freezes(cm)) == 1


def test_a_press_before_the_freeze_controller_is_known_is_retried(node, cm, clock):
    node.freeze_controller_states = {}
    joy(node, clock, 0.0, True)
    assert cm.switch_requests == []
    node.update_freeze_controllers_status()
    joy(node, clock, 0.01, True)

    assert len(freezes(cm)) == 1


def test_a_tap_before_the_freeze_controller_is_known_freezes_once_it_is(node, cm, clock):
    node.freeze_controller_states = {}
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    assert cm.switch_requests == []
    node.update_freeze_controllers_status()

    assert len(freezes(cm)) == 1


def test_a_tap_during_a_controller_manager_outage_freezes_after_it(node, cm, clock):
    cm.available = False
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    node.update_freeze_controllers_status()
    assert cm.switch_requests == []
    cm.available = True
    node.update_freeze_controllers_status()

    assert len(freezes(cm)) == 1


def test_a_gamepad_that_was_gone_during_an_outage_freezes_after_it(node, cm, clock):
    joy(node, clock, 0.0, False)
    cm.available = False
    joy(node, clock, 1.5, False)
    joy(node, clock, 1.6, False)
    cm.available = True
    joy(node, clock, 1.7, False)
    assert cm.switch_requests == []
    node.update_freeze_controllers_status()

    assert len(freezes(cm)) == 1


def test_a_freeze_is_requested_until_the_controller_is_active(node, cm, clock):
    cm.refused = {FREEZE}
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    asked = len(freezes(cm))
    node.update_freeze_controllers_status()
    assert len(freezes(cm)) == asked + 1
    cm.refused = set()
    for _ in range(3):
        node.update_freeze_controllers_status()

    assert cm.states[FREEZE] == "active"
    assert len(freezes(cm)) == asked + 2


def test_a_freeze_controller_loaded_after_the_press_freezes_too(node, cm, clock):
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    for _ in range(3):
        node.update_freeze_controllers_status()
    cm.states[FREEZE_ARM] = "inactive"
    node.update_freeze_controllers_status()

    assert cm.states == {FREEZE: "active", FREEZE_ARM: "active"}
    assert len(freezes(cm)) == 1


def test_a_freeze_that_was_on_and_is_released_elsewhere_is_not_requested_again(node, cm, clock):
    freeze_is_on(node, cm, clock)
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    # Released in the web interface before the next status update
    cm.release_elsewhere(FREEZE)
    node.update_freeze_controllers_status()

    assert cm.states[FREEZE] == "inactive"
    assert len(freezes(cm)) == 1


def test_a_state_change_alone_requests_nothing(node, cm, clock):
    cm.refused = {FREEZE}
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    asked = len(freezes(cm))
    for _ in range(3):
        cm.publish()

    assert len(freezes(cm)) == asked


def test_a_freeze_released_elsewhere_is_not_requested_again(node, cm, clock):
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    cm.release_elsewhere(FREEZE)
    for _ in range(3):
        node.update_freeze_controllers_status()

    assert cm.states[FREEZE] == "inactive"
    assert len(freezes(cm)) == 1


def test_a_release_elsewhere_does_not_drop_what_was_never_frozen(node, cm, clock):
    cm.states[FREEZE_ARM] = "inactive"
    cm.refused = {FREEZE}
    node.update_freeze_controllers_status()
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    # The arm is released at the end of a drive, not by a person who means the e-stop
    cm.release_elsewhere(FREEZE_ARM)
    node.update_freeze_controllers_status()
    cm.refused = set()
    node.update_freeze_controllers_status()

    assert cm.states == {FREEZE: "active", FREEZE_ARM: "inactive"}


def test_a_new_press_freezes_again_what_was_released_elsewhere(node, cm, clock):
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    cm.release_elsewhere(FREEZE)
    cm.available = False
    joy(node, clock, 0.5, True)
    joy(node, clock, 0.55, False)
    cm.available = True
    node.update_freeze_controllers_status()

    assert cm.states[FREEZE] == "active"


def test_a_failed_status_update_keeps_the_request(node, cm, clock):
    node.freeze_controller_states = {}
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    failed = Future()
    failed.set_exception(RuntimeError("no answer"))
    node._handle_status_update_response(failed)
    assert cm.switch_requests == []
    node.update_freeze_controllers_status()

    assert cm.states[FREEZE] == "active"


def test_a_press_right_after_a_repeated_request_is_a_new_one(node, cm, clock):
    cm.refused = {FREEZE}
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    node.update_freeze_controllers_status()
    asked = len(freezes(cm))
    joy(node, clock, 0.06, True)

    assert len(freezes(cm)) > asked


def test_a_freeze_released_by_holding_is_not_requested_again(node, cm, clock):
    freeze_is_on(node, cm, clock)
    stream(node, clock, 0.0, 3.2, True)
    joy(node, clock, 3.3, False)
    node.update_freeze_controllers_status()

    assert cm.states[FREEZE] == "inactive"
    assert len(freezes(cm)) == 1


def test_holding_the_press_that_froze_never_releases(node, cm, clock):
    cm.states[FREEZE_ARM] = "inactive"
    cm.refused = {FREEZE_ARM}
    node.update_freeze_controllers_status()
    stream(node, clock, 0.0, 1.0, True)
    node.update_freeze_controllers_status()
    stream(node, clock, 1.1, 5.0, True)

    assert releases(cm) == []


def test_a_status_update_before_the_switch_is_answered_makes_no_hold_release(node, cm, clock):
    answer = Future()

    def answered_later(request):
        cm.switch_controller(request)
        return answer

    node.switch_controller_client.call_async = answered_later
    joy(node, clock, 0.0, True)
    node.update_freeze_controllers_status()
    answer.set_result(SwitchController.Response(ok=True))
    stream(node, clock, 0.1, 4.0, True)

    assert releases(cm) == []


def test_holding_a_press_right_after_a_release_does_not_release_again(node, cm, clock):
    freeze_is_on(node, cm, clock)
    stream(node, clock, 0.0, 3.2, True)
    joy(node, clock, 3.3, False)
    assert len(releases(cm)) == 1
    stream(node, clock, 3.4, 8.0, True)

    assert cm.states[FREEZE] == "active"
    assert len(releases(cm)) == 1


def test_a_tap_followed_by_a_held_press_does_not_release(node, cm, clock):
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.1, False)
    stream(node, clock, 0.3, 5.0, True)

    assert cm.states[FREEZE] == "active"
    assert releases(cm) == []


@pytest.mark.parametrize("gap", [0.5, 2.5])
def test_a_held_press_with_a_short_gap_does_not_release(node, cm, clock, gap):
    stream(node, clock, -0.5, -0.1, False)
    stream(node, clock, 0.0, gap, True)
    joy(node, clock, gap + 0.05, False)
    stream(node, clock, gap + 0.1, gap + 5.0, True)

    assert cm.states[FREEZE] == "active"
    assert releases(cm) == []


def test_a_press_held_right_after_a_disconnect_does_not_release(node, cm, clock):
    joy(node, clock, 0.0, False)
    tick(node, clock, 1.1)
    joy(node, clock, 1.3, False)
    stream(node, clock, 1.4, 5.0, True)

    assert cm.states[FREEZE] == "active"
    assert releases(cm) == []


def test_a_press_that_began_while_the_gamepad_was_gone_freezes_but_never_releases(node, cm, clock):
    joy(node, clock, 0.0, False)
    for at in (1.1, 2.0, 4.0, 6.0):
        tick(node, clock, at)
        status_update(node, clock, at)
    asked = len(freezes(cm))
    stream(node, clock, 7.0, 11.0, True)
    assert len(freezes(cm)) == asked + 1
    assert releases(cm) == []
    stream(node, clock, 11.1, 11.4, False)
    stream(node, clock, 11.5, 14.7, True)

    assert len(releases(cm)) == 1


def test_a_button_held_when_the_gamepad_went_freezes_when_it_is_back(node, cm, clock):
    stream(node, clock, 0.0, 0.5, True)
    tick(node, clock, 1.6)
    cm.release_elsewhere(FREEZE)
    stream(node, clock, 3.0, 8.0, True)

    assert cm.states[FREEZE] == "active"
    assert releases(cm) == []


def test_no_time_follows_the_system_clock():
    node = EmergencyStopNode()
    timers = [node.control_loop_timer, node.status_update_timer]

    assert node.steady_clock.clock_type == ClockType.STEADY_TIME
    assert [timer.clock.clock_type for timer in timers] == [ClockType.STEADY_TIME] * 2
    assert node.last_joy_received_time.clock_type == ClockType.STEADY_TIME
    node.destroy_node()


def test_a_press_held_a_while_after_a_tap_releases(node, cm, clock):
    joy(node, clock, 0.0, True)
    stream(node, clock, 0.1, 2.4, False)
    stream(node, clock, 2.5, 5.7, True)

    assert cm.states[FREEZE] == "inactive"
    assert len(releases(cm)) == 1


def test_holding_the_press_that_froze_the_rest_does_not_release(node, cm, clock):
    # As in a drive, with the arm frozen and the base free
    cm.states[FREEZE_ARM] = "active"
    node.update_freeze_controllers_status()
    stream(node, clock, 0.0, 5.0, True)
    assert cm.states == {FREEZE: "active", FREEZE_ARM: "active"}
    assert releases(cm) == []
    stream(node, clock, 5.1, 5.4, False)
    stream(node, clock, 5.5, 8.7, True)

    assert cm.states == {FREEZE: "inactive", FREEZE_ARM: "inactive"}


def test_a_freeze_controller_is_requested_once_it_is_configured(node, cm, clock):
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    cm.states[FREEZE_ARM] = "unconfigured"
    node.update_freeze_controllers_status()
    assert freezes(cm, FREEZE_ARM) == []
    cm.states[FREEZE_ARM] = "inactive"
    node.update_freeze_controllers_status()

    assert len(freezes(cm, FREEZE_ARM)) == 1


def test_other_controllers_are_left_alone(node, cm, clock):
    cm.states["joint_trajectory_controller"] = "inactive"
    node.update_freeze_controllers_status()
    joy(node, clock, 0.0, True)
    node.update_freeze_controllers_status()

    assert cm.states == {FREEZE: "active", "joint_trajectory_controller": "inactive"}


def test_a_freeze_controller_that_is_not_configured_does_not_block_a_release(node, cm, clock):
    cm.states[FREEZE_ARM] = "unconfigured"
    cm.refused = {FREEZE_ARM}
    freeze_is_on(node, cm, clock)
    stream(node, clock, 0.0, 3.2, True)

    assert cm.states[FREEZE] == "inactive"


def test_a_freeze_controller_that_refuses_does_not_block_a_release(node, cm, clock):
    cm.states[FREEZE_ARM] = "inactive"
    cm.refused = {FREEZE_ARM}
    status_update(node, clock, -10.0)
    stream(node, clock, 0.0, 5.0, True)
    assert cm.states[FREEZE] == "active"
    assert releases(cm) == []
    stream(node, clock, 5.1, 5.4, False)
    stream(node, clock, 5.5, 8.7, True)

    assert cm.states[FREEZE] == "inactive"
    assert len(releases(cm)) == 1


def test_holding_the_press_that_froze_one_that_refused_before_does_not_release(node, cm, clock):
    cm.states[FREEZE_ARM] = "inactive"
    cm.refused = {FREEZE_ARM}
    status_update(node, clock, -10.0)
    joy(node, clock, 0.0, True)
    stream(node, clock, 0.1, 4.0, False)
    cm.refused = set()
    stream(node, clock, 4.1, 9.0, True)

    assert cm.states == {FREEZE: "active", FREEZE_ARM: "active"}
    assert releases(cm) == []


def test_a_press_before_a_restarted_controller_manager_has_loaded_anything_is_kept(node, cm, clock):
    freeze_is_on(node, cm, clock)
    cm.states = {}
    joy(node, clock, 0.0, True)
    joy(node, clock, 0.05, False)
    cm.states = {FREEZE: "inactive"}
    node.update_freeze_controllers_status()

    assert cm.states[FREEZE] == "active"


def test_a_release_by_holding_ends_the_request_for_one_that_refused(node, cm, clock):
    cm.states[FREEZE_ARM] = "inactive"
    cm.refused = {FREEZE_ARM}
    status_update(node, clock, -10.0)
    joy(node, clock, 0.0, True)
    stream(node, clock, 0.1, 4.0, False)
    stream(node, clock, 4.1, 7.3, True)
    assert len(releases(cm)) == 1
    cm.refused = set()
    node.update_freeze_controllers_status()

    assert cm.states == {FREEZE: "inactive", FREEZE_ARM: "inactive"}


def test_holding_a_press_that_froze_nothing_keeps_the_request(node, cm, clock):
    freeze_is_on(node, cm, clock)
    cm.release_elsewhere(FREEZE)
    cm.refused = {FREEZE}
    stream(node, clock, 0.0, 5.0, True)
    assert releases(cm) == []
    cm.refused = set()
    node.update_freeze_controllers_status()

    assert cm.states[FREEZE] == "active"


def test_holding_a_press_right_after_a_release_elsewhere_does_not_release(node, cm, clock):
    freeze_is_on(node, cm, clock)
    cm.release_elsewhere(FREEZE)
    stream(node, clock, 0.0, 5.0, True)

    assert cm.states[FREEZE] == "active"
    assert releases(cm) == []


def test_holding_a_press_that_is_not_answered_does_not_release(node, cm, clock):
    freeze_is_on(node, cm, clock)
    joy(node, clock, 0.0, True)
    stream(node, clock, 0.1, 0.5, False)
    # Gone, but not known to be, and back without the freeze
    node.list_controllers_client.call_async = lambda _request: Future()
    node.switch_controller_client.call_async = lambda _request: Future()
    stream(node, clock, 0.6, 4.0, True)
    cm.states[FREEZE] = "inactive"
    node.list_controllers_client = FakeClient(cm, cm.list_controllers)
    node.switch_controller_client = FakeClient(cm, cm.switch_controller)
    stream(node, clock, 4.1, 4.5, True)
    status_update(node, clock, 4.5)

    assert cm.states[FREEZE] == "active"
    assert releases(cm) == []


def test_holding_a_press_after_the_controller_manager_restarted_does_not_release(node, cm, clock):
    freeze_is_on(node, cm, clock)
    cm.available = False
    node.update_freeze_controllers_status()
    cm.states[FREEZE] = "inactive"
    cm.available = True
    stream(node, clock, 0.0, 5.0, True)

    assert cm.states[FREEZE] == "active"
    assert releases(cm) == []


def test_a_button_beyond_the_gamepad_does_nothing(node, cm, clock):
    clock.seconds = 100.0
    node.joy_callback(Joy(buttons=[1] * 4))

    assert cm.switch_requests == []
    assert node.warned_button_out_of_range
