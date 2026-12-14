"""Gateway node: the single ZeroMQ endpoint between the top-layer modules and TCMS.

client -> ROS2: commands become VehicleCommand messages, control requests become
ControlRequest service calls to the VCU.
ROS2 -> client: vehicle state and sensor data are published on the PUB socket.
"""
import threading

from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Imu

from tcms import protocol
from tcms_interfaces.msg import VehicleCommand, VehicleState
from tcms_interfaces.srv import ControlRequest

from ..config import load_config
from ..ros import common as topics
from ..ros import conversions
from .server import GatewayServer

VCU_REQUESTS = (protocol.REQUEST_CONTROL, protocol.RELEASE_CONTROL,
                protocol.EMERGENCY_STOP, protocol.RESET_ESTOP)

# sensor type -> (ROS message type, function converting it to the wire payload)
# Add new sensor types here.
SENSOR_TYPES = {
    "camera": (CompressedImage, conversions.compressed_image_to_dict),
    "imu": (Imu, conversions.imu_to_dict),
}


class GatewayNode(Node):
    def __init__(self):
        super().__init__("gateway")
        cfg = load_config()

        self._command_pub = self.create_publisher(VehicleCommand, topics.COMMAND_IN, topics.CONTROL_QOS)
        self._vcu_client = self.create_client(ControlRequest, topics.CONTROL_REQUEST)
        self._server = GatewayServer(cfg["gateway"]["router_bind"], cfg["gateway"]["pub_bind"], self._handle)

        self.create_subscription(VehicleState, topics.VEHICLE_STATE, self._on_state, topics.CONTROL_QOS)
        for sensor in cfg["sensors"]:
            msg_type, convert = SENSOR_TYPES[sensor["type"]]
            forward = self._make_sensor_forwarder(sensor["name"], convert)
            self.create_subscription(msg_type, topics.sensor_topic(sensor["name"]), forward, topics.SENSOR_QOS)

        self._server.start()
        self.get_logger().info("listening on %s and %s" % (cfg["gateway"]["router_bind"], cfg["gateway"]["pub_bind"]))

    def _make_sensor_forwarder(self, name, convert):
        wire_topic = protocol.sensor_topic(name)

        def forward(msg):
            self.get_logger().info(
                "gateway: forwarding sensor %s (%d bytes) to ZeroMQ topic %s" %
                (name, len(msg.data) if hasattr(msg, 'data') else 0, wire_topic))
            self._server.publish(wire_topic, convert(msg))

        return forward

    def _on_state(self, msg):
        self._server.publish(protocol.VEHICLE_STATE, conversions.vehicle_state_to_dict(msg))
        self.get_logger().debug("gateway: forwarded vehicle state to ZeroMQ")

    # --- requests from clients (runs on the ZeroMQ thread) --------------------

    def _handle(self, client_id, msg):
        """Returns the reply for the client, or None for commands (they get no reply)."""
        kind = msg["type"]

        if kind == protocol.COMMAND:
            self._forward_command(client_id, msg)
            return None

        if kind in VCU_REQUESTS:
            ok, reason = self._ask_vcu(kind, msg.get("mode", ""), client_id)
            return {"ok": ok, "reason": reason}

        return {"ok": False, "reason": "UNKNOWN_REQUEST"}

    def _forward_command(self, client_id, msg):
        try:
            cmd = protocol.validate_command(msg)
        except ValueError as error:
            self.get_logger().warning("invalid command: %s" % error, throttle_duration_sec=5.0)
            return
        command = VehicleCommand()
        command.client_id = client_id
        command.speed_mps = cmd["speed_mps"]
        self._command_pub.publish(command)

    def _ask_vcu(self, action, mode, client_id):
        if not self._vcu_client.service_is_ready():
            return False, "VCU_UNAVAILABLE"

        request = ControlRequest.Request()
        request.action = action
        request.mode = str(mode)
        request.client_id = client_id

        answered = threading.Event()
        future = self._vcu_client.call_async(request)
        future.add_done_callback(lambda _: answered.set())
        if not answered.wait(timeout=0.3):
            return False, "VCU_TIMEOUT"
        return future.result().ok, future.result().reason

    def destroy_node(self):
        self._server.stop()
        super().destroy_node()


def main():
    topics.run_node(GatewayNode)
