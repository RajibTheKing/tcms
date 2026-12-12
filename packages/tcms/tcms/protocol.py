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
        traction = float(raw["traction"])
        brake = float(raw["brake"])
    except (KeyError, TypeError, ValueError):
        raise ValueError("'traction' and 'brake' are required numbers")
    for name, value in (("traction", traction), ("brake", brake)):
        if not math.isfinite(value) or not 0.0 <= value <= 1.0:
            raise ValueError("'%s' must be within [0, 1]" % name)
    direction = raw.get("direction")
    if direction not in DIRECTIONS:
        raise ValueError("'direction' must be one of %s" % (DIRECTIONS,))
    return {"traction": traction, "brake": brake, "direction": direction}
