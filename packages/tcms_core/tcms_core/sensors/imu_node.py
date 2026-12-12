"""IMU node: vehicle IMU -> rate-limited copy on /tcms/sensors/<name>.

One process per IMU; started by sensors/manager.py as `python -m ... NAME`.
"""
import sys
import time

from rclpy.node import Node
from sensor_msgs.msg import Imu

from ..config import load_sensor
from ..ros import common as topics


class ImuNode(Node):
    def __init__(self, sensor):
        super().__init__("imu_" + sensor["name"].lower())
        self._min_interval_s = 1.0 / sensor["rate_hz"]
        self._last_sent = 0.0

        self._pub = self.create_publisher(Imu, topics.sensor_topic(sensor["name"]), topics.SENSOR_QOS)
        self.create_subscription(Imu, sensor["source_topic"], self._on_imu, topics.SENSOR_QOS)

    def _on_imu(self, msg):
        now = time.monotonic()
        if now - self._last_sent < self._min_interval_s:
            return  # too soon, skip this sample
        self._last_sent = now
        self._pub.publish(msg)


def main():
    sensor = load_sensor(sys.argv[1])
    topics.run_node(lambda: ImuNode(sensor))


if __name__ == "__main__":
    main()
