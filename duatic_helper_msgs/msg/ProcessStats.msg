# One process in a SystemStats sample.

int32 pid
# The ROS node name when the process runs one node, otherwise its program.
string name
# CPU used in the period, as a share of one core: above 100 for a process busy on several.
float32 cpu_percent
uint64 resident_bytes
