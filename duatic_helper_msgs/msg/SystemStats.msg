# Load of the computer a node runs on over one sample period, published by
# duatic_monitoring's system_stats node.

std_msgs/Header header

# Busy share of the period, 0 to 100: all cores together, then each core.
float32 cpu_percent
float32[] core_percent

# Share of the period in which at least one task waited for the CPU, memory or IO
# (Linux pressure stall information), 0 to 100. NaN when the kernel does not report it.
float32 cpu_pressure_percent
float32 memory_pressure_percent
float32 io_pressure_percent

uint64 memory_total_bytes
uint64 memory_available_bytes

# Hottest thermal zone. NaN without one.
float32 max_temperature_celsius
# Share of the period the CPU package was throttled for heat, 0 to 100. NaN when not reported.
float32 throttle_percent

# The processes that used the most CPU in the period, busiest first. Only those the node
# can see: inside a container, the container's own.
ProcessStats[] top_processes
