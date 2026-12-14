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
        self._sensor_name = sensor["name"]
        self._jpeg_quality = sensor["jpeg_quality"]
        self._min_interval_s = 1.0 / sensor["rate_hz"]
        self._last_sent = 0.0

        self._pub = self.create_publisher(CompressedImage, topics.sensor_topic(sensor["name"]), topics.SENSOR_QOS)
        self.create_subscription(Image, sensor["source_topic"], self._on_image, topics.SENSOR_QOS)
        self.get_logger().info(
            "camera_node %s: subscribed to %s, publishing to %s" %
            (self._sensor_name, sensor["source_topic"], topics.sensor_topic(sensor["name"])))

    def _on_image(self, msg):
        now = time.monotonic()
        if now - self._last_sent < self._min_interval_s:
            self.get_logger().debug(
                "camera_node %s: dropping frame (rate limit)" % self._sensor_name)
            return  # too soon, skip this frame
        self._last_sent = now

        self.get_logger().info(
            "camera_node %s: got raw Image %dx%d, encoding=%s" %
            (self._sensor_name, msg.width, msg.height, msg.encoding))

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
        self.get_logger().info(
            "camera_node %s: published %d-byte JPEG" % (self._sensor_name, len(jpeg)))


def main():
    sensor = load_sensor(sys.argv[1])
    topics.run_node(lambda: CameraNode(sensor))


if __name__ == "__main__":
    main()
