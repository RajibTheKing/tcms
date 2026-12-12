"""Node 2: monitoring system. Combines vehicle state, control authority and health
into the one VehicleState message that is published to the top layer."""
import time

from rclpy.node import Node

from tcms_interfaces.msg import ControlStatus, VehicleState

from ..config import load_config
from ..ros import common as topics
from .health import evaluate


def age_of(received_at):
    return None if received_at is None else time.monotonic() - received_at


class MonitorNode(Node):
    def __init__(self):
        super().__init__("monitor")
        cfg = load_config()["monitor"]
        self._timeout_s = cfg["timeout_s"]
        self._vehicle = None  # last raw vehicle state and when it arrived
        self._vehicle_time = None
        self._control = None  # last VCU status and when it arrived
        self._control_time = None

        self._pub = self.create_publisher(VehicleState, topics.VEHICLE_STATE, topics.CONTROL_QOS)
        self.create_subscription(VehicleState, topics.VEHICLE_STATE_RAW, self._on_vehicle, topics.CONTROL_QOS)
        self.create_subscription(ControlStatus, topics.CONTROL_STATUS, self._on_control, topics.CONTROL_QOS)
        self.create_timer(1.0 / cfg["rate_hz"], self._publish)

    def _on_vehicle(self, msg):
        self._vehicle = msg
        self._vehicle_time = time.monotonic()

    def _on_control(self, msg):
        self._control = msg
        self._control_time = time.monotonic()

    def _publish(self):
        control = self._control
        health, faults = evaluate(
            vehicle_age_s=age_of(self._vehicle_time),
            control_age_s=age_of(self._control_time),
            control_faults=list(control.faults) if control else [],
            emergency_stop=control.emergency_stop if control else False,
            timeout_s=self._timeout_s,
        )

        if self._vehicle is None:  # nothing received yet: publish an empty state with the fault
            out = VehicleState()
            out.stamp = self.get_clock().now().to_msg()
        else:
            out = self._vehicle
        out.authority = control.active_mode if control else "NONE"
        out.health = health
        out.faults = faults
        self._pub.publish(out)


def main():
    topics.run_node(MonitorNode)
