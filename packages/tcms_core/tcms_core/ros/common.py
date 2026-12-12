"""Topic names, QoS profiles and the helper that runs a node."""
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy

# Vehicle side
VEHICLE_STATE_RAW = "/vehicle/state"  # vehicle adapter -> vcu, monitor
VEHICLE_COMMAND = "/tcms/vehicle_command"  # vcu -> vehicle adapter (published at a fixed rate)

# TCMS internal
COMMAND_IN = "/tcms/command_in"  # gateway -> vcu
CONTROL_STATUS = "/tcms/control_status"  # vcu -> monitor
CONTROL_REQUEST = "/tcms/control_request"  # service: gateway -> vcu
VEHICLE_STATE = "/tcms/state"  # monitor -> gateway


def sensor_topic(name):
    return "/tcms/sensors/" + name.lower()


# Control and state are repeated every cycle, so only the newest message matters.
CONTROL_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
# Sensor data may drop frames instead of backing up.
SENSOR_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def run_node(node_class):
    rclpy.init()
    node = node_class()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
