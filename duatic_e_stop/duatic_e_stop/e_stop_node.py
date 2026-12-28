# Copyright 2026 Duatic AG
#
# Redistribution and use in source and binary forms, with or without modification, are permitted provided that
# the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice, this list of conditions, and
#    the following disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions, and
#    the following disclaimer in the documentation and/or other materials provided with the distribution.
#
# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or
#    promote products derived from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED
# WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
# PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
# ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
# TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
# HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
# NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from controller_manager_msgs.msg import ControllerManagerActivity
from controller_manager_msgs.srv import SwitchController, ListControllers
from sensor_msgs.msg import Joy

DISCONNECT_TIMEOUT = Duration(seconds=1.0)
# A press that is held releases only a freeze older than this, any other press is a stop.
FROZEN_BEFORE_RELEASE = Duration(seconds=2.0)
# After a shorter gap a held button is still the same press.
LET_GO_BEFORE_RELEASE = Duration(seconds=0.2)


class EmergencyStopNode(Node):
    def __init__(self):
        super().__init__("dynaarm_emergency_stop_node")

        # Declare and fetch the emergency stop button parameter
        self.declare_parameter("emergency_stop_button", 9)
        self.emergency_stop_button = int(self.get_parameter("emergency_stop_button").value)

        # The system clock can be set back, and nothing would time out until it has caught up
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)

        # Track gamepad state and emergency stop status
        self.gamepad_connected = False
        self.show_gamepad_connected_warning = True
        self.e_stop_button_release = True
        self.e_stop_pressed_state = False
        # Since when the button is up, None while it is pressed or the gamepad is gone.
        self.let_go_time = None
        # Start of the press that releases when it is held, None for one that does not.
        self.emergency_stop_pressed_time = None
        self.last_joy_received_time = self.steady_clock.now()
        self.freeze_controller_states = {}
        # When the last of the active freeze controllers became active, None when there is none.
        self.last_frozen_time = None
        # Freeze controllers seen active since the last request to freeze, None once it is released.
        self.frozen = None
        # Whether the controller manager has answered since the last press or lost gamepad.
        self.switch_answered = False
        self.warned_button_out_of_range = False

        # Service clients for controller manager
        self.list_controllers_client = self.create_client(
            ListControllers, "controller_manager/list_controllers"
        )
        self.switch_controller_client = self.create_client(
            SwitchController, "controller_manager/switch_controller"
        )

        self.joy_subscriber = self.create_subscription(Joy, "joy", self.joy_callback, 10)
        # Published on every change, so that a release made elsewhere is known at once
        self.activity_subscriber = self.create_subscription(
            ControllerManagerActivity,
            "controller_manager/activity",
            self.activity_callback,
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        # Watchdog for the disconnect timeout and the release hold; a press is handled on arrival
        self.control_loop_timer = self.create_timer(0.1, self.control_loop, clock=self.steady_clock)
        # Slow controller status update loop (2s)
        self.status_update_timer = self.create_timer(
            2.0, self.update_freeze_controllers_status, clock=self.steady_clock
        )

    def joy_callback(self, msg: Joy):
        """Updates the e-stop button state and last received time, then acts on them at once."""
        now = self.steady_clock.now()
        # A gap the watchdog has not seen yet is a disconnect all the same.
        self.check_disconnect(now)
        self.last_joy_received_time = now

        if not self.gamepad_connected:
            self.get_logger().info("Gamepad connected.")
            self.gamepad_connected = True

        if self.emergency_stop_button is None or self.emergency_stop_button >= len(msg.buttons):
            if not self.warned_button_out_of_range:
                self.get_logger().warning(
                    f"emergency_stop_button {self.emergency_stop_button} is not among the "
                    f"{len(msg.buttons)} buttons of the gamepad, the e-stop button does nothing."
                )
                self.warned_button_out_of_range = True
            return

        self.e_stop_pressed_state = bool(msg.buttons[self.emergency_stop_button])
        if not self.e_stop_pressed_state and self.let_go_time is None:
            self.let_go_time = now
        self.control_loop()
        if self.e_stop_pressed_state:
            self.let_go_time = None

    def control_loop(self):
        """Handles e-stop, timeouts and controller switching, on every joy message and at 10 Hz."""
        now = self.steady_clock.now()

        # No gamepad connected
        if not self.gamepad_connected:
            self.get_logger().warning("Waiting for gamepad to connect.", throttle_duration_sec=15)

        self.check_disconnect(now)

        # Handle emergency stop activation, again on the next message until the freeze is requested
        if self.e_stop_pressed_state and self.e_stop_button_release:
            self.get_logger().error("EMERGENCY STOP ACTIVATED!", throttle_duration_sec=1.0)
            if self.set_freeze_controller(True):
                self.e_stop_button_release = False
                if self.let_go_time is not None and now - self.let_go_time >= LET_GO_BEFORE_RELEASE:
                    self.emergency_stop_pressed_time = now  # Start tracking press duration

        # Handle emergency stop deactivation (button held for 3 sec)
        elif self.e_stop_pressed_state and self.emergency_stop_pressed_time:
            hold_duration = (now - self.emergency_stop_pressed_time).nanoseconds / 1e9
            if hold_duration >= 3.0:
                if self.was_frozen_before(self.emergency_stop_pressed_time):
                    self.get_logger().info(
                        "Emergency stop button held for 3 sec - Deactivating freeze_controller."
                    )
                    self.set_freeze_controller(False)
                else:
                    self.get_logger().warning(
                        "Emergency stop button held for 3 sec, but this press is a stop. "
                        "Let go and hold it again to release."
                    )
                self.emergency_stop_pressed_time = None  # Reset timer after release

        # Reset release state when button is fully released
        elif not self.e_stop_pressed_state and not self.e_stop_button_release:
            self.e_stop_button_release = True
            self.emergency_stop_pressed_time = None  # Reset timer

    def check_disconnect(self, now):
        """Freezes when no joy message arrived for DISCONNECT_TIMEOUT.

        A press held across the disconnect, or made during it, freezes again when the gamepad is
        back. It never counts towards the 3 s release: the button has to be let go and pressed again.
        """
        if not self.gamepad_connected or now - self.last_joy_received_time <= DISCONNECT_TIMEOUT:
            return
        self.get_logger().warning(
            "Gamepad disconnected! Activating freeze_controller.", throttle_duration_sec=1.0
        )
        self.e_stop_pressed_state = False
        self.e_stop_button_release = True
        self.emergency_stop_pressed_time = None
        self.let_go_time = None
        # Retried on the next tick until the freeze is requested.
        if self.set_freeze_controller(True):
            self.gamepad_connected = False

    def update_freeze_controllers_status(self):
        """Request the freeze controller names and states without waiting for them."""
        if not self.list_controllers_client.service_is_ready():
            self.get_logger().warning("Controller Manager service not available for status update.")
            # A controller manager that is started again comes back without the freeze.
            self.last_frozen_time = None
            return

        request = ListControllers.Request()
        future = self.list_controllers_client.call_async(request)
        future.add_done_callback(self._handle_status_update_response)

    def _states_of(self, future):
        """Returns the state of every controller by its name, or None when the request failed."""
        try:
            result = future.result()
        except Exception as e:
            self.get_logger().warning(f"Failed to update freeze controller states: {e}")
            return None
        if not result:
            return {}
        return {controller.name: controller.state for controller in result.controller}

    def _handle_status_update_response(self, future):
        status = self._states_of(future)
        if status is None:
            return
        self.set_freeze_controllers_status(status)

        if self.frozen is None:
            return
        # Loaded after the freeze was requested, or not activated by it.
        pending = [
            name
            for name, state in self.freeze_controller_states.items()
            if state == "inactive" and name not in self.frozen
        ]
        if not pending:
            return
        self.get_logger().warning(f"Not frozen yet, requesting it again: {pending}")
        if self.switch_freeze_controllers(True, pending) and self.e_stop_pressed_state:
            # The press that is still held has been carried out.
            self.e_stop_button_release = False

    def take_over_states(self):
        """Request the controller states without waiting for them, and only take them over."""
        if not self.list_controllers_client.service_is_ready():
            return
        future = self.list_controllers_client.call_async(ListControllers.Request())
        future.add_done_callback(self._take_over_states_response)

    def _take_over_states_response(self, future):
        status = self._states_of(future)
        if status is not None:
            self.set_freeze_controllers_status(status)

    def activity_callback(self, msg: ControllerManagerActivity):
        """Takes over the states that the controller manager publishes."""
        self.set_freeze_controllers_status(
            {controller.name: controller.state.label for controller in msg.controllers}
        )

    def set_freeze_controllers_status(self, status: dict):
        """Takes over the states of the freeze controllers.

        :param status: State of every controller by its name.
        """
        active_before = self.active_freeze_controllers()
        self.freeze_controller_states = {
            name: state for name, state in status.items() if name.startswith("freeze_controller")
        }
        self.get_logger().debug(f"Freeze controllers and states: {self.freeze_controller_states}")
        active = self.active_freeze_controllers()
        if self.frozen is not None:
            self.frozen |= active
        if not active:
            self.last_frozen_time = None
        elif self.last_frozen_time is None or active - active_before:
            self.last_frozen_time = self.steady_clock.now()

    def active_freeze_controllers(self) -> set:
        """Returns the names of the freeze controllers known to be active."""
        return {name for name, state in self.freeze_controller_states.items() if state == "active"}

    def was_frozen_before(self, press) -> bool:
        """Returns whether a press found the robot frozen, so that holding it releases.

        Without an answer since the press the controller manager may be gone, and the freeze too.

        :param press: Time of the press.
        """
        return (
            self.switch_answered
            and self.last_frozen_time is not None
            and press - self.last_frozen_time > FROZEN_BEFORE_RELEASE
        )

    def get_freeze_controllers_status(self):
        """Returns the cached freeze controller states."""
        return self.freeze_controller_states.copy()

    def set_freeze_controller(self, active: bool) -> bool:
        """Activate or deactivate all freeze_controllers asynchronously.

        The status updates request a freeze again for each freeze controller that has not been
        active since, also for one that is loaded later, until the button is held to release it.
        One that was active and is released elsewhere stays released.

        :param active: True to activate the freeze controllers, False to deactivate them.
        :returns: Whether the switch was requested; False when the controller manager is not
            reachable or no freeze controller is known yet.
        """
        self.frozen = set() if active else None
        self.switch_answered = False
        # Use all known freeze controller names from the latest status
        return self.switch_freeze_controllers(active, list(self.freeze_controller_states.keys()))

    def switch_freeze_controllers(self, active: bool, controller_names: list) -> bool:
        """Request the switch of the given freeze controllers without waiting for it.

        :param active: True to activate the freeze controllers, False to deactivate them.
        :param controller_names: Freeze controllers to switch.
        :returns: Whether the switch was requested; False when the controller manager is not
            reachable or no freeze controller is given.
        """
        if not self.switch_controller_client.service_is_ready():
            self.get_logger().error(
                "Controller Manager service not available, freeze controllers not switched.",
                throttle_duration_sec=1.0,
            )
            return False

        if not controller_names:
            self.get_logger().warning(
                "No freeze_controller found to (de)activate.", throttle_duration_sec=1.0
            )
            return False

        request = SwitchController.Request()
        if active:
            request.activate_controllers = controller_names
            request.deactivate_controllers = []
        else:
            request.activate_controllers = []
            request.deactivate_controllers = controller_names
        request.strictness = SwitchController.Request.BEST_EFFORT

        future = self.switch_controller_client.call_async(request)
        future.add_done_callback(
            lambda future: self.handle_switch_response(future, active, controller_names)
        )
        return True

    def handle_switch_response(self, future, activate, controller_names):
        """Handles the response from the switch_controller request."""
        try:
            response = future.result()
            self.switch_answered = True
            if activate:
                # A switch that changes nothing publishes no activity, so what it found active is
                # asked for. Its answer only updates the states and requests nothing.
                self.take_over_states()
            if response.ok:
                self.get_logger().info(
                    f"Freeze Controllers {'Activated' if activate else 'Deactivated'}: {controller_names}"
                )
            else:
                self.get_logger().warning(
                    "Freeze Controller switch failed. Checking actual state..."
                )

            # Always check and print the actual state of all freeze controllers
            status = self.get_freeze_controllers_status()
            for name, state in status.items():
                self.get_logger().debug(f"Freeze controller '{name}' is in state: {state}")

        except Exception as e:
            self.get_logger().error(f"Service call failed: {str(e)}. Checking actual state...")
            status = self.get_freeze_controllers_status()
            for name, state in status.items():
                self.get_logger().debug(f"Freeze controller '{name}' is in state: {state}")


def main(args=None):
    """Run the node until Ctrl+C or an external context shutdown, then exit cleanly.

    :param args: Command-line arguments forwarded to ``rclpy.init``.
    """
    rclpy.init(args=args)
    node = EmergencyStopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
