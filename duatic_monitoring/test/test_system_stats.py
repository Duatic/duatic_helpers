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


import math
import time

from duatic_monitoring.system_stats_node import (
    SystemSampler,
    busy_percent,
    parse_cpu_times,
    parse_meminfo,
    parse_pressure_us,
    parse_process_stat,
    process_name,
)

PROC_STAT = """cpu  100 0 50 800 50 0 0 0 0 0
cpu0 60 0 20 400 20 0 0 0 0 0
cpu1 40 0 30 400 30 0 0 0 0 0
intr 12345
"""


def test_cpu_times_leave_out_idle_and_iowait():
    assert parse_cpu_times(PROC_STAT) == [(150, 1000), (80, 500), (70, 500)]


def test_busy_percent_is_the_busy_share_of_the_ticks_in_between():
    assert busy_percent((100, 1000), (150, 1100)) == 50.0


def test_busy_percent_without_ticks_in_between_is_zero():
    assert busy_percent((100, 1000), (100, 1000)) == 0.0


def test_pressure_reads_the_some_total():
    text = (
        "some avg10=0.00 avg60=0.00 avg300=0.00 total=44105944\n"
        "full avg10=0.00 avg60=0.00 avg300=0.00 total=0\n"
    )
    assert parse_pressure_us(text) == 44105944


def test_meminfo_in_bytes():
    text = "MemTotal:       2048 kB\nMemFree:        512 kB\nMemAvailable:   1024 kB\n"
    assert parse_meminfo(text) == (2048 * 1024, 1024 * 1024)


def test_process_stat_with_spaces_and_parentheses_in_the_name():
    fields = ["S"] + ["0"] * 10 + ["7", "3"] + ["0"] * 8 + ["42"] + ["0"] * 20
    assert parse_process_stat("123 (a (b) c) " + " ".join(fields)) == ("a (b) c", 10, 42)


def test_process_named_by_its_ros_node():
    cmdline = b"/usr/bin/python3\0/ws/lib/pkg/node\0--ros-args\0-r\0__node:=estop_monitor\0"
    assert process_name(cmdline, "python3") == "estop_monitor"


def test_python_process_named_by_its_script():
    assert process_name(b"/usr/bin/python3\0/opt/ros/jazzy/bin/ros2\0bag\0", "python3") == "ros2"


def test_python_with_options_named_by_the_interpreter():
    assert process_name(b"/usr/bin/python3\0-c\0print(1)\0", "python3") == "python3"


def test_process_named_by_its_program():
    assert process_name(b"/usr/bin/dockerd\0-H\0fd://\0", "dockerd") == "dockerd"


def test_program_with_a_rewritten_command_line_named_by_its_first_word():
    assert process_name(b"/usr/lib/electron/electron app.asar --flag\0", "electron") == "electron"


def test_process_without_command_line_keeps_its_kernel_name():
    assert process_name(b"", "kworker/0:1") == "kworker/0:1"


def test_sampler_reports_the_load_of_this_machine():
    sampler = SystemSampler(top_count=3)
    deadline = time.monotonic() + 0.2
    while time.monotonic() < deadline:
        pass
    msg = sampler.sample()

    assert 0.0 <= msg.cpu_percent <= 100.0
    assert len(msg.core_percent) > 0
    assert 0 < msg.memory_available_bytes <= msg.memory_total_bytes
    for value in (msg.cpu_pressure_percent, msg.memory_pressure_percent, msg.io_pressure_percent):
        assert math.isnan(value) or 0.0 <= value <= 100.0
    # This test kept a core busy, so it is among the busiest processes.
    assert 1 <= len(msg.top_processes) <= 3
    assert max(p.cpu_percent for p in msg.top_processes) > 0.0
