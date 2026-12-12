"""Camera node: raw vehicle image -> rate-limited JPEG on /tcms/sensors/<name>.

One process per camera; started by sensors/manager.py as `python -m ... NAME`.
"""
import sys
import time

from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image

from ..config import load_sensor
from ..ros import common as topics
from ..ros.conversions import image_to_jpeg


class CameraNode(Node):
    def __init__(self, sensor):
        super().__init__("camera_" + sensor["name"].lower())
        self._jpeg_quality = sensor["jpeg_quality"]
        self._min_interval_s = 1.0 / sensor["rate_hz"]
        self._last_sent = 0.0

        self._pub = self.create_publisher(CompressedImage, topics.sensor_topic(sensor["name"]), topics.SENSOR_QOS)
        self.create_subscription(Image, sensor["source_topic"], self._on_image, topics.SENSOR_QOS)

    def _on_image(self, msg):
        now = time.monotonic()
        if now - self._last_sent < self._min_interval_s:
            return  # too soon, skip this frame
        self._last_sent = now

        try:
            jpeg = image_to_jpeg(msg.data, msg.height, msg.width, msg.step, msg.encoding, self._jpeg_quality)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)
            return

        out = CompressedImage()
        out.header = msg.header
        out.format = "jpeg"
        out.data = jpeg
        self._pub.publish(out)


def main():
    sensor = load_sensor(sys.argv[1])
    topics.run_node(lambda: CameraNode(sensor))


if __name__ == "__main__":
    main()
