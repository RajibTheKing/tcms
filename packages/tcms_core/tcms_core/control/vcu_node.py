"""Node 1: vehicle control unit (VCU).

Receives client commands from the gateway, applies the rules in core.py and
publishes a command to the vehicle adapter at a fixed rate, always, so a
silent VCU is noticed.
"""
from rclpy.node import Node

from tcms_interfaces.msg import ControlStatus, VehicleCommand, VehicleState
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
        self._last_status_text = ""

        self._command_pub = self.create_publisher(VehicleCommand, topics.VEHICLE_COMMAND, topics.CONTROL_QOS)
        self._status_pub = self.create_publisher(ControlStatus, topics.CONTROL_STATUS, topics.CONTROL_QOS)
        self.create_subscription(VehicleState, topics.VEHICLE_STATE_RAW, self._on_state, topics.CONTROL_QOS)
        self.create_subscription(VehicleCommand, topics.COMMAND_IN, self._on_command, topics.CONTROL_QOS)
        self.create_service(ControlRequest, topics.CONTROL_REQUEST, self._on_request)
        self.create_timer(1.0 / cfg["rate_hz"], self._step)

    def _on_state(self, msg):
        state = models.VehicleState(msg.speed_mps, msg.direction, msg.traction, msg.brake, msg.emergency_stop)
        self._vcu.on_vehicle_state(state)

    def _on_command(self, msg):
        self.get_logger().debug("command from %s: traction=%.2f brake=%.2f dir=%s" % (
            msg.client_id, msg.traction, msg.brake, msg.direction))
        cmd = models.Command(msg.traction, msg.brake, msg.direction)
        if not self._vcu.on_command(msg.client_id, cmd):
            self.get_logger().debug("ignored command from non-holder %s" % msg.client_id,
                                    throttle_duration_sec=5.0)

    def _on_request(self, request, response):
        response.ok, response.reason = self._vcu.handle_request(
            request.action, request.mode, request.client_id)
        self.get_logger().info("%s mode=%s client=%s -> %s %s" % (
            request.action, request.mode, request.client_id[:8], response.ok, response.reason))
        return response

    def _step(self):
        vcu = self._vcu
        cmd = vcu.step()

        command = VehicleCommand()
        command.source = vcu.source
        command.client_id = vcu.client_id
        command.traction = cmd.traction
        command.brake = cmd.brake
        command.direction = cmd.direction
        command.emergency_stop = cmd.emergency_stop
        self._command_pub.publish(command)

        status = ControlStatus()
        status.active_mode = vcu.mode
        status.holder_client_id = vcu.client_id
        status.emergency_stop = vcu.estop
        status.output_source = vcu.source
        status.faults = vcu.faults
        self._status_pub.publish(status)

        # Log only when something changes, e.g. an emergency stop dropping control.
        text = "status: authority=%s estop=%s faults=%s" % (vcu.mode, vcu.estop, vcu.faults)
        if text != self._last_status_text:
            self._last_status_text = text
            self.get_logger().info(text)


def main():
    topics.run_node(VcuNode)
