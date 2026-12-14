"""Minimal manual controller: take control, accelerate gently, then brake and release.

Usage: python examples/manual_control.py [tcp://localhost:5555]
No ROS2 needed, only `pip install packages/tcms`.

Camera frames are appended raw to a single .h264 file per camera.
Each run gets a timestamped filename so runs never overwrite each other:

    captured_videos/front_20261214_183022.h264
    captured_videos/rear_20261214_183022.h264

Each access unit is written with a leading Annex B start code so the file is
decodable by ffplay from any point. Recording starts at the next H.264
keyframe with SPS/PPS. Play with
`ffplay -f h264 -framerate 15 captured_videos/front_TIMESTAMP.h264`,
using the source's actual frame rate. Raw H.264 has no timestamps, and dropped
messages can cause corruption until the next keyframe; this is not a lossless
recording transport. Other camera formats are not supported by this example.
"""
import atexit
import os
import sys
import time
from datetime import datetime
from tcms import TCMSClient

FRAME_DIR = "captured_videos"
TIMESTAMP = datetime.now().strftime("%Y%m%d_%H%M%S")

_front_file = None
_rear_file = None


def _open_camera_file(name):
    os.makedirs(FRAME_DIR, exist_ok=True)
    path = os.path.join(FRAME_DIR, "%s_%s.h264" % (name, TIMESTAMP))
    f = open(path, "ab")
    print("recording %s camera -> %s" % (name, path))
    return f


def on_vehicle_state(state):
    print("speed=%.2f m/s dir=%s authority=%s health=%s faults=%s" % (
        state["speed_mps"], state["direction"], state["authority"], state["health"], state["faults"]))


def _record_camera(frame, name, output):
    if frame["format"].lower() != "h264":
        raise ValueError("camera %s: expected h264, got %s" % (name, frame["format"]))
    data = frame["data"]
    if output is None:
        output = _open_camera_file(name)
    output.write(data)
    output.flush()
    return output


def on_front_camera(frame):
    global _front_file
    _front_file = _record_camera(frame, "front", _front_file)


def on_rear_camera(frame):
    global _rear_file
    _rear_file = _record_camera(frame, "rear", _rear_file)


def _close_files():
    global _front_file, _rear_file
    if _front_file is not None:
        _front_file.close()
        _front_file = None
    if _rear_file is not None:
        _rear_file.close()
        _rear_file = None


atexit.register(_close_files)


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
