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

"""Each component description lists the parameters its node declares, with their defaults."""

from pathlib import Path

import pytest
import rclpy
import yaml

from duatic_monitoring.estop_monitor_node import EstopMonitorNode
from duatic_monitoring.failure_snapshot_node import FailureSnapshotNode
from duatic_monitoring.gamepad_battery_node import GamepadBatteryNode

COMPONENTS = Path(__file__).parent.parent / "components"
# Stands for a parameter the description gives no default, which a node has to be given
REQUIRED = object()


@pytest.fixture(scope="module", autouse=True)
def ros(tmp_path_factory):
    # The failure snapshot node does not start without a session directory
    session_dir = tmp_path_factory.mktemp("snapshots") / "session"
    rclpy.init(
        args=[
            "--ros-args",
            "-r",
            "__ns:=/component_descriptions_test",
            "-p",
            f"session_dir:={session_dir}",
        ]
    )
    yield
    rclpy.shutdown()


def declared_parameters(node_type):
    """Return the parameters a node declares itself, by name, without those every node has."""
    plain = rclpy.create_node("plain")
    node = node_type()
    try:
        common = plain.get_parameters_by_prefix("")
        return {
            name: node.get_parameter(name).value
            for name in node.get_parameters_by_prefix("")
            if name not in common
        }
    finally:
        node.destroy_node()
        plain.destroy_node()


@pytest.mark.parametrize(
    "component, node_type",
    [
        ("failure_snapshot", FailureSnapshotNode),
        ("estop_monitor", EstopMonitorNode),
        ("gamepad_battery", GamepadBatteryNode),
    ],
)
def test_a_description_lists_the_parameters_of_its_node(component, node_type):
    description = yaml.safe_load((COMPONENTS / f"{component}.yaml").read_text())
    described = {
        name: entry.get("default_value", REQUIRED)
        for name, entry in description["parameters"].items()
    }
    declared = declared_parameters(node_type)
    assert set(described) == set(declared)
    defaults = {name: value for name, value in described.items() if value is not REQUIRED}
    assert defaults == {name: declared[name] for name in defaults}
