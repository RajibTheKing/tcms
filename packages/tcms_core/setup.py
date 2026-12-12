import os
from glob import glob

from setuptools import find_namespace_packages, setup

package_name = "tcms_core"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_namespace_packages(include=["tcms_core", "tcms_core.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="TCMS",
    maintainer_email="todo@example.com",
    description="TCMS ROS2 nodes",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "vcu_node = tcms_core.control.vcu_node:main",
            "gateway_node = tcms_core.gateway.gateway_node:main",
            "vehicle_adapter_node = tcms_core.vehicle.adapter_node:main",
            "monitor_node = tcms_core.monitoring.monitor_node:main",
            "sensor_manager = tcms_core.sensors.manager:main",
        ],
    },
)
