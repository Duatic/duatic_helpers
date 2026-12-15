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

"""Each component description agrees with its node: the parameters, and the executable."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix
import pytest
import rclpy
from rclpy.parameter import Parameter
import yaml

from duatic_monitoring.estop_monitor_node import EstopMonitorNode
from duatic_monitoring.failure_snapshot_node import FailureSnapshotNode
from duatic_monitoring.gamepad_battery_node import GamepadBatteryNode

PACKAGE = "duatic_monitoring"
COMPONENTS = Path(__file__).parent.parent / "components"
# What a description calls the type of a parameter
TYPE_NAMES = {
    Parameter.Type.BOOL: "bool",
    Parameter.Type.INTEGER: "int",
    Parameter.Type.DOUBLE: "double",
    Parameter.Type.STRING: "string",
}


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
    """Return the type and value of each parameter a node declares itself, by name.

    The parameters every node has are left out.
    """
    plain = rclpy.create_node("plain")
    node = node_type()
    try:
        common = plain.get_parameters_by_prefix("")
        return {
            name: (TYPE_NAMES[node.get_parameter(name).type_], node.get_parameter(name).value)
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
    parameters = description["parameters"]
    declared = declared_parameters(node_type)
    assert {name: entry["type"] for name, entry in parameters.items()} == {
        name: kind for name, (kind, _) in declared.items()
    }
    # A parameter without a default in its description is one the node has to be given
    defaults = {
        name: entry["default_value"]
        for name, entry in parameters.items()
        if "default_value" in entry
    }
    assert defaults == {name: declared[name][1] for name in defaults}


@pytest.mark.parametrize("component", ["failure_snapshot", "estop_monitor", "gamepad_battery"])
def test_a_description_names_an_installed_executable(component):
    description = yaml.safe_load((COMPONENTS / f"{component}.yaml").read_text())
    executable = Path(get_package_prefix(PACKAGE)) / "lib" / PACKAGE / description["executable"]
    assert executable.is_file()
