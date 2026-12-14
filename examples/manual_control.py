"""Minimal manual controller: take control, accelerate gently, then brake and release.

Usage: python examples/manual_control.py [tcp://localhost:5555]
No ROS2 needed, only `pip install packages/tcms`.
"""
import sys
import time
from tcms import TCMSClient


def on_vehicle_state(state):
    print("speed=%.2f m/s dir=%s authority=%s health=%s faults=%s" % (
        state["speed_mps"], state["direction"], state["authority"], state["health"], state["faults"]))


def on_front_camera(frame):
    if not hasattr(on_front_camera, "count"):
        on_front_camera.count = 0
        on_front_camera.bytes = 0
        on_front_camera.format = None
        on_front_camera.last_print = 0.0
    on_front_camera.count += 1
    on_front_camera.bytes += len(frame["data"])
    on_front_camera.format = frame["format"]
    now = time.monotonic()
    if now - on_front_camera.last_print >= 1.0:
        print("front camera: %d frames in last 1s, %d bytes/s, format=%s" % (
            on_front_camera.count, on_front_camera.bytes, on_front_camera.format))
        on_front_camera.count = 0
        on_front_camera.bytes = 0
        on_front_camera.last_print = now


def on_rear_camera(frame):
    if not hasattr(on_rear_camera, "count"):
        on_rear_camera.count = 0
        on_rear_camera.bytes = 0
        on_rear_camera.format = None
        on_rear_camera.last_print = 0.0
    on_rear_camera.count += 1
    on_rear_camera.bytes += len(frame["data"])
    on_rear_camera.format = frame["format"]
    now = time.monotonic()
    if now - on_rear_camera.last_print >= 1.0:
        print("rear camera: %d frames in last 1s, %d bytes/s, format=%s" % (
            on_rear_camera.count, on_rear_camera.bytes, on_rear_camera.format))
        on_rear_camera.count = 0
        on_rear_camera.bytes = 0
        on_rear_camera.last_print = now


def main():
    endpoint = sys.argv[1] if len(sys.argv) > 1 else "tcp://localhost:5555"
    with TCMSClient(endpoint) as tcms:
        tcms.subscribe("VEHICLE_STATE", callback=on_vehicle_state)
        tcms.sensors.subscribe("front", callback=on_front_camera)
        tcms.sensors.subscribe("rear", callback=on_rear_camera)

        if not tcms.request_control("MANUAL"):
            sys.exit("control denied: " + tcms.last_reason)
        try:
            while True:
                print("sending speed_mps=0.4 (Ctrl+C to release control and brake)...")
                tcms.send_command({"speed_mps": 0.4})  # stays active
                time.sleep(5.0)

        except KeyboardInterrupt:
            tcms.release_control()


if __name__ == "__main__":
    main()
