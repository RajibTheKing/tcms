"""Gazebo vehicle, reached through the gateway socket.

The Gazebo simulation runs in another Docker container. This client talks to
the gateway over a TCP socket (host/port from GAZEBO_GATEWAY_HOST and
GAZEBO_GATEWAY_PORT, defaulting to host.docker.internal:8555), doing the two
things every gateway client does:

  * **The socket:** reads the gateway's JSON lines, keeps the latest of each
    (hello, state, ended, refused), and sends the speeds asked for.
  * **The cameras:** reads each camera's RTSP stream (from hello['cameras'])
    and keeps its latest H.264 picture, like a network camera that drops out.

The VehicleAdapterNode uses this via apply() / read_state().
"""
from __future__ import annotations

import collections
import json
import os
import socket
import threading
import time

import gi

gi.require_version("Gst", "1.0")
from gi.repository import GLib, Gst  # noqa: E402

from sensor_msgs.msg import CompressedImage

from ..models import Command, VehicleState
from ..ros import common as topics

# Gateway socket (JSON lines, one connection held open).
# Override with GAZEBO_GATEWAY_HOST / GAZEBO_GATEWAY_PORT when the simulator
# runs on another container on the same host and host.docker.internal is not
# reachable from this container (e.g. Docker Desktop bridge networking).
_GATEWAY_HOST = os.environ.get("GAZEBO_GATEWAY_HOST", "host.docker.internal")
_GATEWAY_PORT = int(os.environ.get("GAZEBO_GATEWAY_PORT", "8555"))
GATEWAY = (_GATEWAY_HOST, _GATEWAY_PORT)

# RTSP port for camera streams served by the gateway.
# Override with GAZEBO_RTSP_PORT.
RTSP_PORT = int(os.environ.get("GAZEBO_RTSP_PORT", "8554"))

# Simulation tuning (used by the gateway to generate state + camera streams).
STATE_HZ = 10.0      # state lines per simulated second
BITRATE_KBPS = 4000  # each camera stream's bitrate, kbit/s

# Reconnect backoff (seconds).
_RECONNECT_BASE = 0.5
_RECONNECT_MAX = 30.0


class Train:
    """The gateway's socket: what it said last, and the speeds to send."""

    def __init__(self, logger) -> None:
        self._logger = logger
        self._lock = threading.Lock()
        self._lines = None  # the connection, while there is one
        self.greeted = threading.Event()
        self.hello: dict = {}  # module, cameras
        self.state: dict | None = None  # session, time, speed, pose
        self.ended: int | None = None  # the session that ended last
        self.refused: dict | None = None  # the last refusal: line, why
        self._state_time: float | None = None  # when state was last received
        self._backoff = _RECONNECT_BASE

    def run(self) -> None:
        """Hold one gateway connection; read lines; reconnect with backoff if it drops."""
        while True:
            try:
                connection = socket.create_connection(GATEWAY, timeout=5.0)
                # self._logger.debug("gazebo: connected to gateway at %s:%d" % (GATEWAY[0], GATEWAY[1]))
            except OSError as error:
                self._logger.warning(
                    "gazebo: cannot connect to %s:%d (%s), retrying in %.1fs"
                    % (GATEWAY[0], GATEWAY[1], error, self._backoff))
                time.sleep(self._backoff)
                self._backoff = min(_RECONNECT_MAX, self._backoff * 2.0)
                continue

            # Connection succeeded: reset backoff and read lines.
            self._backoff = _RECONNECT_BASE
            lines = connection.makefile("rwb")
            with self._lock:
                self._lines = lines
            try:
                for line in lines:
                    self._heard(json.loads(line))
            except (OSError, ValueError) as error:
                self._logger.warning("gazebo: gateway connection error: %s" % error)
            with self._lock:
                self._lines = None
            # self._logger.warning("gazebo: the gateway went away; reconnecting")

    def ask(self, speed: float) -> bool:
        """Ask for a speed, m/s, backward where negative."""
        with self._lock:
            if self._lines is None:
                return False
            self._lines.write(json.dumps({"speed": speed}).encode() + b"\n")
            self._lines.flush()
        self._logger.debug("gazebo: asked for %.2f m/s" % speed)
        return True

    def _heard(self, message: dict) -> None:
        with self._lock:
            if "hello" in message:
                self.hello = message["hello"]
                self.greeted.set()
                self._logger.debug("gazebo: greeted, %s" % self.hello)
            elif "state" in message:
                if self.state is None or message["state"]["session"] != self.state["session"]:
                    self._logger.debug("gazebo: run %s began" % message["state"]["session"])
                self.state = message["state"]
                self._state_time = time.monotonic()
            elif "ended" in message:
                self.ended = message["ended"]["session"]
                self._logger.debug("gazebo: run %s ended" % self.ended)
            elif "refused" in message:
                self.refused = message["refused"]
                self._logger.warning("gazebo: refused, %s" % self.refused["why"])

    def snapshot(self) -> dict:
        with self._lock:
            running = self.state is not None and self.ended != self.state["session"]
            return {
                "connected": self._lines is not None,
                "module": self.hello.get("module"),
                "running": running,
                "state": self.state,
                "refused": self.refused,
            }

    def state_fresh(self, timeout_s: float) -> bool:
        """True if a state message arrived within timeout_s seconds."""
        with self._lock:
            if self._state_time is None:
                return False
            return time.monotonic() - self._state_time <= timeout_s


class Camera:
    """A camera's stream, its latest picture kept as H.264 bytes; read
    again whenever it ends (each run's end), as a network camera that drops
    out."""

    def __init__(self, name: str, address: str, logger, on_picture, width: int = 640, height: int = 360) -> None:
        self.name, self.address = name, address
        self._size = f"width={width},height={height}"
        self._publish = on_picture
        self._lock = threading.Lock()
        self._picture: bytes | None = None
        self._times: collections.deque[float] = collections.deque(maxlen=60)
        self._pipeline = None
        self._logger = logger
        self._logger.debug("gazebo: camera %s opening RTSP stream %s" % (self.name, self.address))
        GLib.idle_add(self._open)

    def picture(self) -> bytes | None:
        with self._lock:
            return self._picture

    def rate(self) -> float:
        """Pictures a second, over the last second."""
        now = time.monotonic()
        with self._lock:
            return float(sum(1 for t in self._times if now - t <= 1.0))

    def _open(self) -> bool:
        # address is a full RTSP URL (host:port). RTSP_PORT is the default port
        # used by the gateway for camera streams.
        #
        # The gateway already serves H.264 over RTSP, so we depay the RTP H.264
        # payload and parse it into Annex B access units, repeating SPS/PPS with
        # every access unit so clients (and ffplay) can start decoding at any point.
        #
        # NOTE (width/height): with pure H.264 passthrough the resolution is that of
        # the gateway's RTSP stream; width/height are accepted as the target size and
        # are best enforced at the gateway/source.  To force a resolution inside this
        # container instead, replace the pipeline with a decode->videoscale->
        # video/x-raw,width=W,height=H->x264enc chain (higher CPU, generation loss).
        self._pipeline = Gst.parse_launch(
            f"rtspsrc location={self.address} protocols=tcp latency=0 ! "
            "rtph264depay ! h264parse config-interval=0 ! "
            "video/x-h264,stream-format=byte-stream,alignment=au ! "
            "appsink name=pictures emit-signals=true max-buffers=1 drop=true sync=false"
        )
        self._pipeline.get_by_name("pictures").connect("new-sample", self._on_picture)
        bus = self._pipeline.get_bus()
        bus.add_signal_watch()
        bus.connect("message::eos", self._again)
        bus.connect("message::error", self._again)
        self._pipeline.set_state(Gst.State.PLAYING)
        return False  # once

    def _on_picture(self, sink) -> Gst.FlowReturn:
        buffer = sink.emit("pull-sample").get_buffer()
        picture = buffer.extract_dup(0, buffer.get_size())
        with self._lock:
            self._picture = picture
            self._times.append(time.monotonic())
        self._publish(picture)
        return Gst.FlowReturn.OK

    def _again(self, _bus, message) -> None:
        if message.type == Gst.MessageType.ERROR:
            error, debug = message.parse_error()
            self._logger.error("gazebo: camera %s pipeline error: %s (%s)" % (self.name, error, debug))
        self._pipeline.set_state(Gst.State.NULL)
        GLib.timeout_add(1000, self._open)


class GazeboBackend:
    def __init__(self, node, cmd_topic, odom_topic, odom_timeout_s, standstill_speed_mps):
        # ROS2 topic params are ignored: we use the gateway socket instead.
        self._node = node
        self._odom_timeout_s = odom_timeout_s
        self._standstill_speed_mps = standstill_speed_mps
        self._cmd = Command()

        self._train = Train(node.get_logger())
        self._cameras: dict[str, Camera] = {}
        self._camera_pubs: dict = {}

        # Start GStreamer main loop in a thread.
        Gst.init(None)
        self._glib_thread = threading.Thread(target=GLib.MainLoop().run, name="gst-main", daemon=True)
        self._glib_thread.start()

        # Start the gateway socket reader thread.
        self._socket_thread = threading.Thread(target=self._train.run, name="gateway-socket", daemon=True)
        self._socket_thread.start()

        # Wait for the gateway to greet us so we know the camera addresses.
        # Don't block forever: if the gateway is down we still want the node
        # to come up and keep retrying in the background.
        greeted = self._train.greeted.wait(timeout=30.0)
        if greeted:
            node.get_logger().debug("gazebo: gateway hello received, %d cameras" %
                                   len(self._train.hello.get("cameras", {})))
            self._camera_pubs = {}
            for name, address in self._train.hello.get("cameras", {}).items():
                # The gateway advertises cameras as rtsp://0.0.0.0:...; from
                # inside this container we must reach them via host.docker.internal.
                address = address.replace("0.0.0.0", _GATEWAY_HOST)
                topic = topics.sensor_topic(name)
                self._camera_pubs[name] = node.create_publisher(
                    CompressedImage, topic, topics.SENSOR_QOS)
                self._cameras[name] = Camera(
                    name, address, node.get_logger(),
                    lambda picture, name=name: self._publish_camera(name, picture))
                node.get_logger().debug("gazebo: camera %s subscribed, publishing to %s" %
                                       (name, topic))
        else:
            node.get_logger().warning("gazebo: no gateway hello within 30s; retrying in background")

    def apply(self, cmd):
        self._cmd = cmd
        self._train.ask(float(cmd.speed_mps))

    def read_state(self):
        """None if the gateway has not reported recently."""
        if not self._train.state_fresh(self._odom_timeout_s):
            return None

        state = self._train.state
        if state is None:
            return None

        speed = float(state.get("speed", 0.0))  # signed: negative = reverse
        if abs(speed) <= self._standstill_speed_mps:
            direction = "NEUTRAL"
        elif speed > 0:
            direction = "FORWARD"
        else:
            direction = "REVERSE"

        return VehicleState(speed, direction)

    def _publish_camera(self, name: str, picture: bytes) -> None:
        """Publish each H.264 access unit once, in stream order."""
        stamp = self._node.get_clock().now().to_msg()
        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.format = "h264"
        msg.data = picture
        self._camera_pubs[name].publish(msg)
