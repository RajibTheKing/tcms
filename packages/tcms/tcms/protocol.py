"""Wire protocol shared by the client SDK and the TCMS gateway. No ROS2 imports.

Two ZeroMQ channels (the PUB port is the router port + 1 by default):
  * DEALER <-> ROUTER  requests and commands (msgpack dicts with a "type")
  * SUB    <-  PUB     [topic, msgpack payload] for vehicle state and sensors
"""
import math

import msgpack

MODES = ("MANUAL", "REMOTE", "AUTONOMOUS")
DIRECTIONS = ("FORWARD", "REVERSE", "NEUTRAL")

# Request types (client -> gateway)
COMMAND = "COMMAND"  # fire-and-forget, no reply
REQUEST_CONTROL = "REQUEST_CONTROL"
RELEASE_CONTROL = "RELEASE_CONTROL"
EMERGENCY_STOP = "EMERGENCY_STOP"
RESET_ESTOP = "RESET_ESTOP"
PING = "PING"

# Published topics
VEHICLE_STATE = "VEHICLE_STATE"


def sensor_topic(name):
    return "SENSOR/" + name.upper()


def pack(obj):
    return msgpack.packb(obj, use_bin_type=True)


def unpack(data):
    return msgpack.unpackb(data, raw=False)


def validate_command(raw):
    """Return a normalised command dict or raise ValueError."""
    if not isinstance(raw, dict):
        raise ValueError("command must be a dict")
    try:
        speed_mps = float(raw["speed_mps"])
    except (KeyError, TypeError, ValueError):
        raise ValueError("'speed_mps' is required and must be a number")
    # if not math.isfinite(speed_mps) or speed_mps < 0.0:
    #     raise ValueError("'speed_mps' must be a non-negative number")
    return {"speed_mps": speed_mps}
