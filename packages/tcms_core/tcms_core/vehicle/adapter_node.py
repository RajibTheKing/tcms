"""Vehicle adapter: the only node that touches the vehicle (simulated or physical).

Applies the VCU's command and publishes the raw vehicle state.
"""

from rclpy.node import Node

from tcms_interfaces.msg import VehicleCommand, VehicleState

from ..config import load_config
from ..models import Command
from ..ros import common as topics
from .gazebo import GazeboBackend
from .mock import MockBackend
from .physical import PhysicalBackend

EMERGENCY_BRAKE = Command(speed_mps=0.0)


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
        self._backend = create_backend(self, cfg)

        self._state_pub = self.create_publisher(VehicleState, topics.VEHICLE_STATE_RAW, topics.CONTROL_QOS)
        self.create_subscription(VehicleCommand, topics.VEHICLE_COMMAND, self._on_command, topics.CONTROL_QOS)
        self.create_timer(1.0 / cfg["rate_hz"], self._cycle)

    def _on_command(self, msg):
        self.get_logger().debug("command from %s: speed_mps=%.2f" % (
            msg.client_id, msg.speed_mps))
        cmd = Command(speed_mps=msg.speed_mps)
        self._backend.apply(cmd)

    def _cycle(self):
        state = self._backend.read_state()
        # self.get_logger().debug("raw vehicle state: speed_mps=%.2f" % (state.speed_mps if state else float("nan")))
        if state is None:
            # self.get_logger().warning("no vehicle state received; publishing nothing")
            return  # no feedback from the vehicle: stay silent, the VCU and monitor notice

        msg = VehicleState()
        msg.stamp = self.get_clock().now().to_msg()
        msg.speed_mps = float(state.speed_mps)
        msg.direction = state.direction
        self._state_pub.publish(msg)

    def destroy_node(self):
        self._backend.apply(EMERGENCY_BRAKE)
        super().destroy_node()


def main():
    topics.run_node(VehicleAdapterNode)
