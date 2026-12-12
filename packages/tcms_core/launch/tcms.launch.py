"""Starts every TCMS node as its own process; settings come from tcms.yaml.

Respawn brings a crashed node back. While the VCU is down, the vehicle adapter's
watchdog keeps the vehicle braked.
"""
from launch import LaunchDescription
from launch_ros.actions import Node

from tcms_core.config import load_config

# executable -> logger name (used to set the log level of that node only)
NODES = {
    "vehicle_adapter_node": "vehicle_adapter",
    "vcu_node": "vcu",
    "monitor_node": "monitor",
    "gateway_node": "gateway",
    "sensor_manager": "sensor_manager",
}


def generate_launch_description():
    log_level = load_config()["log_level"]

    nodes = []
    for executable, logger in NODES.items():
        node = Node(
            package="tcms_core",
            executable=executable,
            output="screen",
            respawn=True,
            respawn_delay=1.0,
            arguments=["--ros-args", "--log-level", logger + ":=" + log_level],
        )
        nodes.append(node)

    return LaunchDescription(nodes)
