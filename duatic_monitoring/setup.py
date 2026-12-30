from glob import glob

from setuptools import find_packages, setup

package_name = "duatic_monitoring"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/components", glob("components/*.yaml")),
        ("share/ament_index/resource_index/duatic_components", ["resource/" + package_name]),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "gamepad_battery_node = duatic_monitoring.gamepad_battery_node:main",
            "battery_monitor_node = duatic_monitoring.battery_monitor_node:main",
            "failure_snapshot_node = duatic_monitoring.failure_snapshot_node:main",
            "estop_monitor_node = duatic_monitoring.estop_monitor_node:main",
            "failure_snapshot_logs = duatic_monitoring.failure_snapshot_logs:main",
            "failure_snapshot = duatic_monitoring.failure_snapshot:main",
        ],
    },
)
