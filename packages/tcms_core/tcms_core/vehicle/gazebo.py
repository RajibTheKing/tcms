"""Gazebo vehicle, reached through ROS2 topics.

ASSUMPTION - adapt to the real simulation interface (this is the only file that
should need to change):
  * commands go out as std_msgs/Float32MultiArray [traction, brake, direction_sign]
  * the speed comes from nav_msgs/Odometry (twist.twist.linear.x)
Bridge the Gazebo topics with ros_gz_bridge in the simulation's own launch file.
"""
import time

from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray

from ..models import Command, VehicleState

DIRECTION_SIGN = {"FORWARD": 1.0, "REVERSE": -1.0, "NEUTRAL": 0.0}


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
        traction, brake = (0.0, 1.0) if cmd.emergency_stop else (cmd.traction, cmd.brake)
        msg = Float32MultiArray()
        msg.data = [float(traction), float(brake), DIRECTION_SIGN[cmd.direction]]
        self._cmd_pub.publish(msg)

    def read_state(self):
        """None if the simulation has not reported recently."""
        if self._odom_time is None or time.monotonic() - self._odom_time > self._odom_timeout_s:
            return None

        speed = abs(self._velocity_x)
        if speed <= self._standstill_speed_mps:
            direction = self._cmd.direction
        elif self._velocity_x > 0:
            direction = "FORWARD"
        else:
            direction = "REVERSE"

        cmd = self._cmd
        return VehicleState(speed, direction, cmd.traction, cmd.brake, cmd.emergency_stop)
