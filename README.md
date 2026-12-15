# duatic_helpers
[![Jazzy](https://github.com/Duatic/duatic_helpers/raw/badges/jazzy.svg)](https://github.com/Duatic/duatic_helpers/actions/workflows/ci.yml)
[![Kilted](https://github.com/Duatic/duatic_helpers/raw/badges/kilted.svg)](https://github.com/Duatic/duatic_helpers/actions/workflows/ci.yml)
[![Lyrical](https://github.com/Duatic/duatic_helpers/raw/badges/lyrical.svg)](https://github.com/Duatic/duatic_helpers/actions/workflows/ci.yml)
[![Rolling](https://github.com/Duatic/duatic_helpers/raw/badges/rolling.svg)](https://github.com/Duatic/duatic_helpers/actions/workflows/ci.yml)

This repository contains ROS 2 related helper scripts and robotics libraries used at [Duatic](https://duatic.com).

## Packages

This repository is structured as a monorepo and contains the following packages:

* **`duatic_helpers`**: General ROS 2 support functionality, including launch, management, and testing utilities
* **`duatic_joint_state_merger`**: A small C++ node that merges the joint states of every publisher on a topic into one complete set and republishes it at a fixed rate, for consumers that need all joints but not the controller rate. The output is latched, so one read of the current set needs no wait.
* **`duatic_kinematics`**: High-performance, ROS-agnostic robotics mathematics and kinematics solvers (e.g., JAX-optimized Inverse Kinematics using PyRoki).
* **`duatic_monitoring`**: Hardware monitoring nodes for battery state publishing (gamepad, LiTime BMS, aggregator) and for recording a rosbag snapshot around a failure (`failure_snapshot.launch.py`). A snapshot is taken on a hardware e-stop, or by any node calling the `failure_snapshot/trigger` service.
* **`duatic_topic_buffer`**: A C++ node, `topic_buffer`, that keeps the recent messages of a set of topics in memory (60 s by default), images included, and writes the messages of the requested topics in a time window to a bag when its `topic_buffer/save_bag` service is called. A skill that fails calls it, so its capture holds what it read. `failure_snapshot.launch.py` starts it and keeps the captures within the snapshots' disk budget.
* **`duatic_topic_sampler`**: Reads ROS topics on demand instead of through a callback per message. Its subscriptions live on a node no executor spins, so a Python process can use a topic at the controller rate, such as `/joint_states` or the drive states, without paying the executor for every message. `latest_joints()` merges the joints of several publishers.
* **`duatic_robot_logging`**: Host configuration, not a ROS package: a persistent journal without rate limit or syslog copy, and the `/var/log/duatic/snapshots` directory. Installed as the `duatic-robot-logging` Debian package.
* **`duatic_system_stats`**: A C++ node that publishes the load of the computer once per second: CPU per core, pressure stalls, memory, temperature, throttling and the busiest processes. `failure_snapshot.launch.py` starts it, so each snapshot shows it.

## Installation & Dependencies

While standard ROS dependencies are resolved via `package.xml` and `rosdep`, the `duatic_kinematics` package relies on specific Python libraries (such as custom GitHub forks) that `rosdep` cannot resolve automatically.

Before building your workspace, please ensure you install the Python requirements manually (or add this step to your Dockerfile):

```bash
# Navigate to your workspace root, then run:
pip3 install -r src/duatic_helpers/duatic_kinematics/requirements.txt
```

## License

The contents are licensed under the BSD-3-Clause [license](LICENSE), note that some files are under a different license (Apache 2.0).
Images in this repository are to be licensed separately if you want to use them for any other usecase than forking this repository. Please open an issue in order to get in touch with us.

## Contributing

Please see the [Contributing guide](./CONTRIBUTING.md)
