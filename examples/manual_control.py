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
    print("front camera: %d bytes %s" % (len(frame["data"]), frame["format"]))


def on_rear_camera(frame):
    print("rear camera: %d bytes %s" % (len(frame["data"]), frame["format"]))


def main():
    endpoint = sys.argv[1] if len(sys.argv) > 1 else "tcp://localhost:5555"
    with TCMSClient(endpoint) as tcms:
        tcms.subscribe("VEHICLE_STATE", callback=on_vehicle_state)
        tcms.sensors.subscribe("FRONT_CAMERA", callback=on_front_camera)
        tcms.sensors.subscribe("REAR_CAMERA", callback=on_rear_camera)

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
