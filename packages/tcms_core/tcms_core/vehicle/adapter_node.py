"""Vehicle adapter: the only node that touches the vehicle (simulated or physical).

Applies the VCU's command every cycle and publishes the raw vehicle state. If the
VCU goes silent, it applies an emergency brake by itself (watchdog).
"""
import time

from rclpy.node import Node

from tcms_interfaces.msg import VehicleCommand, VehicleState

from ..config import load_config
from ..models import Command
from ..ros import common as topics
from .gazebo import GazeboBackend
from .mock import MockBackend
from .physical import PhysicalBackend

EMERGENCY_BRAKE = Command(traction=0.0, brake=1.0, direction="NEUTRAL", emergency_stop=True)


def create_backend(node, cfg):
    """The backend is chosen by cfg["backend"]; its settings are in the section of the same name."""
    name = cfg["backend"]
    if name == "mock":
        return MockBackend(**cfg["mock"])
    if name == "gazebo":
        return GazeboBackend(node, **cfg["gazebo"])
    if name == "physical":
        return PhysicalBackend(**cfg["physical"])
    raise ValueError("unknown vehicle backend: %s" % name)


class VehicleAdapterNode(Node):
    def __init__(self):
        super().__init__("vehicle_adapter")
        cfg = load_config()["vehicle"]
        self._watchdog_s = cfg["watchdog_s"]
        self._backend = create_backend(self, cfg)
        self._cmd = None
        self._cmd_time = 0.0

        self._state_pub = self.create_publisher(VehicleState, topics.VEHICLE_STATE_RAW, topics.CONTROL_QOS)
        self.create_subscription(VehicleCommand, topics.VEHICLE_COMMAND, self._on_command, topics.CONTROL_QOS)
        self.create_timer(1.0 / cfg["rate_hz"], self._cycle)

    def _on_command(self, msg):
        self._cmd = Command(msg.traction, msg.brake, msg.direction, msg.emergency_stop)
        self._cmd_time = time.monotonic()

    def _cycle(self):
        vcu_silent = self._cmd is None or time.monotonic() - self._cmd_time > self._watchdog_s
        if vcu_silent:
            self.get_logger().warning("VCU silent, applying emergency brake", throttle_duration_sec=2.0)
            self._backend.apply(EMERGENCY_BRAKE)
        else:
            self._backend.apply(self._cmd)

        state = self._backend.read_state()
        if state is None:
            return  # no feedback from the vehicle: stay silent, the VCU and monitor notice

        msg = VehicleState()
        msg.stamp = self.get_clock().now().to_msg()
        msg.speed_mps = float(state.speed_mps)
        msg.direction = state.direction
        msg.traction = float(state.traction)
        msg.brake = float(state.brake)
        msg.emergency_stop = state.emergency_stop
        self._state_pub.publish(msg)

    def destroy_node(self):
        self._backend.apply(EMERGENCY_BRAKE)
        super().destroy_node()


def main():
    topics.run_node(VehicleAdapterNode)
