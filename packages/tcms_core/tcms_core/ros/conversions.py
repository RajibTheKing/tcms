"""Conversions between ROS messages and wire payloads.

Duck-typed on purpose: these functions only read attributes, so they need no
ROS2 imports and can be tested with plain objects.
"""

_CHANNELS = {"mono8": 1, "rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}


def stamp_to_float(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def vehicle_state_to_dict(msg):
    return {
        "stamp": stamp_to_float(msg.stamp),
        "speed_mps": float(msg.speed_mps),
        "direction": msg.direction,
        "traction": float(msg.traction),
        "brake": float(msg.brake),
        "emergency_stop": bool(msg.emergency_stop),
        "authority": msg.authority,
        "health": msg.health,
        "faults": list(msg.faults),
    }


def compressed_image_to_dict(msg):
    return {
        "stamp": stamp_to_float(msg.header.stamp),
        "frame_id": msg.header.frame_id,
        "format": msg.format,
        "data": bytes(msg.data),
    }


def imu_to_dict(msg):
    o, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
    return {
        "stamp": stamp_to_float(msg.header.stamp),
        "orientation": [o.x, o.y, o.z, o.w],
        "angular_velocity": [w.x, w.y, w.z],
        "linear_acceleration": [a.x, a.y, a.z],
    }


def image_to_jpeg(data, height, width, step, encoding, quality=70):
    """Encode a raw sensor_msgs/Image buffer as JPEG bytes."""
    import cv2
    import numpy as np

    channels = _CHANNELS.get(encoding)
    if channels is None:
        raise ValueError("unsupported image encoding: %s" % encoding)
    img = np.frombuffer(data, np.uint8).reshape(height, step)[:, : width * channels]
    img = img.reshape(height, width, channels)
    if encoding == "rgb8":
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    elif encoding == "rgba8":
        img = cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    elif encoding == "bgra8":
        img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    elif encoding == "mono8":
        img = img[:, :, 0]
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise ValueError("JPEG encoding failed")
    return buf.tobytes()
