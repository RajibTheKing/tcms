"""Gazebo vehicle, reached through ROS2 topics.

ASSUMPTION - adapt to the real simulation interface (this is the only file that
should need to change):
  * commands go out as std_msgs/Float32MultiArray [speed_mps]
  * the speed comes from nav_msgs/Odometry (twist.twist.linear.x)
Bridge the Gazebo topics with ros_gz_bridge in the simulation's own launch file.
"""
import time

from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray

from ..models import Command, VehicleState


class GazeboBackend:
    def __init__(self, node, cmd_topic, odom_topic, odom_timeout_s, standstill_speed_mps):
        self._cmd_pub = node.create_publisher(Float32MultiArray, cmd_topic, 1)
        node.create_subscription(Odometry, odom_topic, self._on_odom, 1)
        self._odom_timeout_s = odom_timeout_s
        self._standstill_speed_mps = standstill_speed_mps
        self._cmd = Command()
        self._velocity_x = 0.0
        self._odom_time = None

    def _on_odom(self, msg):
        self._velocity_x = msg.twist.twist.linear.x
        self._odom_time = time.monotonic()

    def apply(self, cmd):
        self._cmd = cmd
        msg = Float32MultiArray()
        msg.data = [float(cmd.speed_mps)]
        self._cmd_pub.publish(msg)

    def read_state(self):
        """None if the simulation has not reported recently."""
        if self._odom_time is None or time.monotonic() - self._odom_time > self._odom_timeout_s:
            return None

        speed = self._velocity_x  # signed: negative = reverse
        if abs(speed) <= self._standstill_speed_mps:
            direction = "NEUTRAL"
        elif speed > 0:
            direction = "FORWARD"
        else:
            direction = "REVERSE"

        return VehicleState(speed, direction)
