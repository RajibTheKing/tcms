"""Node 1: vehicle control unit (VCU).

Receives client commands from the gateway, applies the rules in core.py and
publishes a single command to the vehicle adapter when a command is received.
"""
from rclpy.node import Node

from tcms_interfaces.msg import VehicleCommand, VehicleState
from tcms_interfaces.srv import ControlRequest

from .. import models
from ..config import load_config
from ..ros import common as topics
from .core import VehicleControlUnit


class VcuNode(Node):
    def __init__(self):
        super().__init__("vcu")
        cfg = load_config()["vcu"]
        self._vcu = VehicleControlUnit(cfg)

        self._command_pub = self.create_publisher(VehicleCommand, topics.VEHICLE_COMMAND, topics.CONTROL_QOS)
        self.create_subscription(VehicleState, topics.VEHICLE_STATE_RAW, self._on_state, topics.CONTROL_QOS)
        self.create_subscription(VehicleCommand, topics.COMMAND_IN, self._on_command, topics.CONTROL_QOS)
        self.create_service(ControlRequest, topics.CONTROL_REQUEST, self._on_request)

    def _on_state(self, msg):
        state = models.VehicleState(msg.speed_mps, msg.direction)
        self._vcu.on_vehicle_state(state)

    def _on_command(self, msg):
        self.get_logger().debug("command from %s: speed_mps=%.2f" % (
            msg.client_id, msg.speed_mps))
        cmd = models.Command(speed_mps=msg.speed_mps)
        if not self._vcu.on_command(msg.client_id, cmd):
            self.get_logger().debug("ignored command from non-holder %s" % msg.client_id,
                                    throttle_duration_sec=5.0)
            return
        self._publish(cmd)

    def _on_request(self, request, response):
        self.get_logger().debug("request from %s: action=%s mode=%s" % (
            request.client_id, request.action, request.mode))
        response.ok, response.reason = self._vcu.handle_request(
            request.action, request.mode, request.client_id)
        self.get_logger().info("%s mode=%s client=%s -> %s %s" % (
            request.action, request.mode, request.client_id[:8], response.ok, response.reason))
        return response

    def _publish(self, cmd):
        vcu = self._vcu
        command = VehicleCommand()
        command.source = vcu.source
        command.client_id = vcu.client_id
        command.speed_mps = cmd.speed_mps
        self._command_pub.publish(command)


def main():
    topics.run_node(VcuNode)
