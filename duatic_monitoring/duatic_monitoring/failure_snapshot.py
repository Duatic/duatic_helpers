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

"""Runs failure_snapshot.launch.py as one process, for process managers that start single executables.

Usage: ros2 run duatic_monitoring failure_snapshot [<argument>:=<value>]... [--ros-args -r __ns:=<namespace>]

The arguments are those of the launch file. Of the ROS arguments only the namespace is used: the
launch file runs in it, as when a launch file includes it in a namespace. The launch file runs in a
child process, so that SIGINT and SIGTERM both stop the recorders and nodes before it exits. It exits
with 1 when the launch file ends without being asked to, such as when the session directory cannot be
created.
"""

import os
import signal
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import PushRosNamespace


def split_arguments(argv):
    """Return the launch arguments as a dict and the namespace that the ROS arguments set, or ''."""
    launch_arguments = {}
    namespace = ""
    ros_arguments = False
    index = 0
    while index < len(argv):
        argument = argv[index]
        if argument == "--ros-args":
            ros_arguments = True
        elif argument == "--":
            ros_arguments = False
        elif ros_arguments:
            if argument in ("-r", "--remap") and index + 1 < len(argv):
                index += 1
                if argv[index].startswith("__ns:="):
                    namespace = argv[index][len("__ns:=") :]
        elif ":=" in argument:
            name, value = argument.split(":=", 1)
            launch_arguments[name] = value
        else:
            raise ValueError(f"'{argument}' is not <argument>:=<value>")
        index += 1
    return launch_arguments, namespace


CHILD = "DUATIC_FAILURE_SNAPSHOT_CHILD"


def run_launch_file():
    try:
        launch_arguments, namespace = split_arguments(sys.argv[1:])
    except ValueError as error:
        sys.exit(f"failure_snapshot: {error}")
    launch_file = os.path.join(
        get_package_share_directory("duatic_monitoring"), "launch", "failure_snapshot.launch.py"
    )
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file), launch_arguments=launch_arguments.items()
    )
    # Started by a process manager, not a terminal: the children get no Ctrl-C of their own
    service = LaunchService(noninteractive=True)
    service.include_launch_description(
        LaunchDescription([GroupAction([PushRosNamespace(namespace), include])])
    )
    return service.run()


def main():
    if os.environ.get(CHILD):
        sys.exit(run_launch_file())
    asked = []
    child = None

    def stop(signum, frame):
        # Launch orphans its processes on SIGTERM, so the child is only ever sent SIGINT
        if not asked:
            asked.append(signum)
            if child is not None:
                child.send_signal(signal.SIGINT)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    child = subprocess.Popen([sys.argv[0], *sys.argv[1:]], env={**os.environ, CHILD: "1"})
    if asked:
        child.send_signal(signal.SIGINT)
    code = child.wait()
    if not asked:
        sys.exit(
            f"failure_snapshot: the launch file ended on its own with {code}, see its log above"
        )
    sys.exit(code)


if __name__ == "__main__":
    main()
