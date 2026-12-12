"""Sensor processing unit: starts one process per sensor in the config and restarts
the ones that die.

Every sensor is its own ROS2 node in its own process (no shared GIL, and one
crashing driver cannot take down the others). To add a sensor type, write a node
module in this package, register it in SENSOR_MODULES and list the sensor in the config.
This program itself is a plain process supervisor, no ROS2 imports.
"""
import subprocess
import sys
import time

from ..config import load_config

SENSOR_MODULES = {
    "camera": "tcms_core.sensors.camera_node",
    "imu": "tcms_core.sensors.imu_node",
}


def start(sensor):
    module = SENSOR_MODULES[sensor["type"]]
    return subprocess.Popen([sys.executable, "-m", module, sensor["name"]])


def restart_dead(processes, sensors):
    for sensor in sensors:
        name = sensor["name"]
        if processes[name].poll() is not None:
            print("[sensor_manager] %s exited with %s, restarting" % (name, processes[name].returncode), flush=True)
            processes[name] = start(sensor)


def main():
    sensors = load_config()["sensors"]
    processes = {sensor["name"]: start(sensor) for sensor in sensors}
    try:
        while True:
            time.sleep(1)
            restart_dead(processes, sensors)
    except KeyboardInterrupt:
        pass
    finally:
        for process in processes.values():
            process.terminate()
