"""Tests for the gamepad emergency stop.

The controller manager is replaced by an in-process fake, and the node's clock by one the test
sets, so joy messages and watchdog ticks can be fed at chosen times without spinning.
"""

import pytest
import rclpy
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import Joy

from duatic_e_stop.e_stop_node import EmergencyStopNode

E_STOP = 9
FREEZE = "freeze_controller"


class FakeControllerManager:
    """Holds the freeze controller's state and records every switch request."""

    def __init__(self):
        self.state = "inactive"
        self.available = True
        self.switch_requests = []

    def list_controllers(self, _request):
        response = ListControllers.Response()
        response.controller.append(ControllerState(name=FREEZE, state=self.state))
        return response

    def switch_controller(self, request):
        self.switch_requests.append(request)
        if FREEZE in request.activate_controllers:
            self.state = "active"
        if FREEZE in request.deactivate_controllers:
            self.state = "inactive"
        return SwitchController.Response(ok=True)


class FakeClient:
    def __init__(self, cm, handler):
        self.cm = cm
        self.handler = handler

    def wait_for_service(self, timeout_sec=None):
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
    e_stop.get_clock = lambda: clock
    e_stop.list_controllers_client = FakeClient(cm, cm.list_controllers)
    e_stop.switch_controller_client = FakeClient(cm, cm.switch_controller)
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


def freezes(cm):
    return [r for r in cm.switch_requests if FREEZE in r.activate_controllers]


def releases(cm):
    return [r for r in cm.switch_requests if FREEZE in r.deactivate_controllers]


def freeze_is_on(node, cm):
    """Puts the freeze controller in the state the node saw before the next press."""
    cm.state = "active"
    node.update_freeze_controllers_status()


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
    freeze_is_on(node, cm)
    stream(node, clock, 0.0, 2.9, True)
    assert releases(cm) == []
    stream(node, clock, 3.0, 3.2, True)

    assert len(releases(cm)) == 1


def test_a_press_held_across_a_disconnect_never_releases(node, cm, clock):
    freeze_is_on(node, cm)
    stream(node, clock, 0.0, 0.5, True)
    stream(node, clock, 2.0, 6.0, True)

    assert releases(cm) == []
    assert len(freezes(cm)) == 2


def test_after_a_disconnect_a_new_press_and_hold_releases(node, cm, clock):
    freeze_is_on(node, cm)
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


def test_a_button_beyond_the_gamepad_does_nothing(node, cm, clock):
    clock.seconds = 100.0
    node.joy_callback(Joy(buttons=[1] * 4))

    assert cm.switch_requests == []
    assert node.warned_button_out_of_range
