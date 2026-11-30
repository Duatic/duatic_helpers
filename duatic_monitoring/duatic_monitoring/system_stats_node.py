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


"""Publishes the load of the computer once per period, so failure snapshots show it.

Reads the kernel's counters under /proc and /sys. They describe the whole machine, also
inside a container, except the process list: a container sees only its own processes.
"""

import math
import os
import time
from glob import glob
from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from duatic_helper_msgs.msg import ProcessStats, SystemStats

CLOCK_TICKS_PER_SEC = os.sysconf("SC_CLK_TCK")
PAGE_BYTES = os.sysconf("SC_PAGE_SIZE")
READ_BYTES = 1 << 16
PRESSURE_RESOURCES = ("cpu", "memory", "io")
THROTTLE_FILE = "/sys/devices/system/cpu/cpu0/thermal_throttle/package_throttle_total_time_ms"
PYTHON_PREFIX = "python"


def parse_cpu_times(text: str) -> list[tuple[int, int]]:
    """Return the busy and total clock ticks in /proc/stat, all cores first, then each core."""
    times = []
    for line in text.splitlines():
        if not line.startswith("cpu"):
            break
        # user nice system idle iowait irq softirq steal. Guest time is counted in user.
        ticks = [int(v) for v in line.split()[1:9]]
        total = sum(ticks)
        times.append((total - ticks[3] - ticks[4], total))
    return times


def busy_percent(old: tuple[int, int], new: tuple[int, int]) -> float:
    """Return the busy share between two (busy, total) tick counts, 0 to 100."""
    total = new[1] - old[1]
    return 100.0 * (new[0] - old[0]) / total if total > 0 else 0.0


def parse_pressure_us(text: str) -> int:
    """Return the microseconds in which some task stalled, from a /proc/pressure file."""
    return int(text.split("\n", 1)[0].rsplit("total=", 1)[1])


def parse_meminfo(text: str) -> tuple[int, int]:
    """Return the total and available memory in bytes, from /proc/meminfo."""
    values = {}
    for line in text.splitlines():
        key, _, rest = line.partition(":")
        if key in ("MemTotal", "MemAvailable"):
            values[key] = int(rest.split()[0]) * 1024
    return values["MemTotal"], values["MemAvailable"]


def parse_process_stat(text: str) -> tuple[str, int, int]:
    """Return the name, CPU ticks and resident pages in a /proc/<pid>/stat."""
    # The name is in parentheses and may contain spaces and parentheses itself.
    end = text.rindex(")")
    fields = text[end + 2 :].split()
    # fields[0] is field 3 of proc(5): utime is 14, stime 15, rss 24.
    return text[text.index("(") + 1 : end], int(fields[11]) + int(fields[12]), int(fields[21])


def process_name(cmdline: bytes, fallback: str) -> str:
    """Name a process by the ROS node it runs, else by its program, else by fallback."""
    args = [a.decode(errors="replace") for a in cmdline.split(b"\0") if a]
    for arg in args:
        if arg.startswith("__node:="):
            return arg.split(":=", 1)[1]
    if not args:
        return fallback
    # Some programs rewrite their command line into one string with spaces.
    program = os.path.basename(args[0].split(" ", 1)[0])
    if program.startswith(PYTHON_PREFIX) and len(args) > 1 and not args[1].startswith("-"):
        return os.path.basename(args[1])
    return program


def read_file(fd: int) -> str:
    """Read a /proc or /sys file from the start, through a descriptor kept open."""
    return os.pread(fd, READ_BYTES, 0).decode()


def open_readable(path: str) -> Optional[int]:
    """Open a file that is read every period, or return None when it cannot be read."""
    try:
        fd = os.open(path, os.O_RDONLY)
        read_file(fd)
    except OSError:
        return None
    return fd


class SystemSampler:
    """Turns the kernel's cumulative counters into the load over each period."""

    def __init__(self, top_count: int):
        self._top_count = top_count
        self._stat_fd = os.open("/proc/stat", os.O_RDONLY)
        self._meminfo_fd = os.open("/proc/meminfo", os.O_RDONLY)
        self._pressure_fds = {r: open_readable(f"/proc/pressure/{r}") for r in PRESSURE_RESOURCES}
        self._thermal_fds = [
            fd
            for fd in map(open_readable, glob("/sys/class/thermal/thermal_zone*/temp"))
            if fd is not None
        ]
        self._throttle_fd = open_readable(THROTTLE_FILE)

        self._time_ns = None
        self._cpu = []
        self._pressure_us = {}
        self._throttle_ms = 0
        self._process_ticks = {}
        self.sample()

    def sample(self) -> SystemStats:
        """Read the counters and return the load since the previous sample."""
        now_ns = time.monotonic_ns()
        period_sec = (now_ns - self._time_ns) / 1e9 if self._time_ns is not None else 0.0
        self._time_ns = now_ns
        msg = SystemStats()

        cpu = parse_cpu_times(read_file(self._stat_fd))
        if self._cpu:
            msg.cpu_percent = busy_percent(self._cpu[0], cpu[0])
            msg.core_percent = [busy_percent(o, n) for o, n in zip(self._cpu[1:], cpu[1:])]
        self._cpu = cpu

        msg.memory_total_bytes, msg.memory_available_bytes = parse_meminfo(
            read_file(self._meminfo_fd)
        )

        pressure = []
        for resource in PRESSURE_RESOURCES:
            fd = self._pressure_fds[resource]
            if fd is None:
                pressure.append(math.nan)
                continue
            stalled_us = parse_pressure_us(read_file(fd))
            previous_us = self._pressure_us.get(resource, stalled_us)
            self._pressure_us[resource] = stalled_us
            pressure.append(_share(stalled_us - previous_us, period_sec * 1e6))
        (
            msg.cpu_pressure_percent,
            msg.memory_pressure_percent,
            msg.io_pressure_percent,
        ) = pressure

        temperatures = []
        for fd in self._thermal_fds:
            try:
                temperatures.append(int(read_file(fd)) / 1000.0)
            except (OSError, ValueError):
                pass
        msg.max_temperature_celsius = max(temperatures, default=math.nan)

        msg.throttle_percent = math.nan
        if self._throttle_fd is not None:
            throttle_ms = int(read_file(self._throttle_fd))
            msg.throttle_percent = _share(throttle_ms - self._throttle_ms, period_sec * 1e3)
            self._throttle_ms = throttle_ms

        if self._top_count > 0:
            msg.top_processes = self._top_processes(period_sec)
        return msg

    def _top_processes(self, period_sec: float) -> list[ProcessStats]:
        """Return the processes that used the most CPU since the previous sample."""
        ticks = {}
        busiest = []
        for entry in os.scandir("/proc"):
            if not entry.name.isdigit():
                continue
            pid = int(entry.name)
            try:
                with open(f"/proc/{pid}/stat") as stat:
                    name, process_ticks, pages = parse_process_stat(stat.read())
            except (OSError, ValueError):
                continue
            ticks[pid] = process_ticks
            # A process that started in the period has used all its ticks in it.
            used = process_ticks - self._process_ticks.get(pid, 0)
            busiest.append((used, pid, name, pages))
        self._process_ticks = ticks
        if period_sec <= 0:
            return []

        busiest.sort(reverse=True)
        top = []
        for used, pid, name, pages in busiest[: self._top_count]:
            try:
                with open(f"/proc/{pid}/cmdline", "rb") as cmdline:
                    name = process_name(cmdline.read(), name)
            except OSError:
                pass
            top.append(
                ProcessStats(
                    pid=pid,
                    name=name,
                    cpu_percent=100.0 * used / CLOCK_TICKS_PER_SEC / period_sec,
                    resident_bytes=pages * PAGE_BYTES,
                )
            )
        return top


def _share(part: float, whole: float) -> float:
    """Return part as a percentage of whole, 0 when whole is not positive."""
    return 100.0 * part / whole if whole > 0 else 0.0


class SystemStatsNode(Node):
    """Publishes the load of the computer on system_stats once per period."""

    def __init__(self):
        super().__init__("system_stats")
        self.declare_parameter("period_sec", 1.0)
        self.declare_parameter("top_processes", 5)

        self._sampler = SystemSampler(self.get_parameter("top_processes").value)
        self._publisher = self.create_publisher(SystemStats, "system_stats", 10)
        self._timer = self.create_timer(self.get_parameter("period_sec").value, self._publish)

    def _publish(self) -> None:
        msg = self._sampler.sample()
        msg.header.stamp = self.get_clock().now().to_msg()
        self._publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SystemStatsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
