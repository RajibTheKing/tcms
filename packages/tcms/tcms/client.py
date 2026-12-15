"""Minimal TCMS client SDK (no ROS2).

Commands and control requests run on the caller's thread (use them from one thread).
Every subscribe() starts its own thread that owns its own socket and runs the
callback there, so a slow callback only delays its own topic.
"""
import threading
import time
import traceback
import uuid

import zmq

from . import protocol


class TCMSError(Exception):
    pass


class TCMSTimeout(TCMSError):
    pass


class _Sensors:
    def __init__(self, client):
        self._client = client

    def subscribe(self, name, callback):
        self._client.subscribe(protocol.sensor_topic(name), callback)


class TCMSClient:
    def __init__(self, endpoint="tcp://localhost:5555", pub_endpoint=None,
                 client_id=None, timeout=1.0):
        base, _, port = endpoint.rpartition(":")
        self._endpoint = endpoint
        self._pub_endpoint = pub_endpoint or "%s:%d" % (base, int(port) + 1)
        # Stable identity: the same client_id keeps its control authority across reconnects.
        self.client_id = client_id or uuid.uuid4().hex
        self.last_reason = ""  # why the last request was denied
        self.sensors = _Sensors(self)
        self._timeout = timeout
        self._req_id = 0
        self._threads = []
        self._closing = False
        self._ctx = None

    def connect(self):
        if self._ctx:
            return
        self._closing = False
        self._ctx = zmq.Context()
        self._dealer = self._ctx.socket(zmq.DEALER)
        self._dealer.setsockopt(zmq.IDENTITY, self.client_id.encode())
        self._dealer.setsockopt(zmq.LINGER, 0)
        self._dealer.connect(self._endpoint)

    def close(self):
        if not self._ctx:
            return
        self._closing = True
        for thread in self._threads:
            thread.join()  # each thread closes its own socket
        self._threads = []
        self._dealer.close(0)
        self._ctx.term()
        self._ctx = None

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *exc):
        self.close()

    # --- control (wait for the vehicle side to answer) ----------------------

    def request_control(self, mode):
        """True if control was granted; False if denied (see last_reason)."""
        if mode not in protocol.MODES:
            raise ValueError("mode must be one of %s" % (protocol.MODES,))
        return self._request(protocol.REQUEST_CONTROL, mode=mode)

    def release_control(self):
        return self._request(protocol.RELEASE_CONTROL)

    def emergency_stop(self):
        """Allowed for any client, with or without control authority."""
        return self._request(protocol.EMERGENCY_STOP)

    def reset_emergency_stop(self):
        return self._request(protocol.RESET_ESTOP)

    def _request(self, type_, **fields):
        self._req_id += 1
        self._send(dict(fields, type=type_, id=self._req_id))
        deadline = time.monotonic() + self._timeout
        while True:
            remaining_ms = int((deadline - time.monotonic()) * 1000)
            if remaining_ms <= 0 or not self._dealer.poll(remaining_ms):
                raise TCMSTimeout("no reply to %s within %.1fs" % (type_, self._timeout))
            reply = protocol.unpack(self._dealer.recv())
            if reply.get("id") == self._req_id:  # ignore late replies to older requests
                self.last_reason = reply.get("reason", "")
                return bool(reply.get("ok"))

    # --- commands and data ---------------------------------------------------

    def send_command(self, command):
        """Send a command. It stays active until you send a new one, release control or stop."""
        msg = protocol.validate_command(command)
        msg["type"] = protocol.COMMAND
        self._send(msg)

    def subscribe(self, topic, callback):
        """Call callback(payload_dict) for every message on topic, on its own thread."""
        self._check_connected()
        thread = threading.Thread(target=self._listen, args=(topic, callback), daemon=True)
        thread.start()
        self._threads.append(thread)

    def _listen(self, topic, callback):
        sock = self._ctx.socket(zmq.SUB)
        sock.setsockopt(zmq.LINGER, 0)
        sock.setsockopt(zmq.RCVHWM, 20)  # a slow callback drops data instead of lagging
        sock.setsockopt(zmq.SUBSCRIBE, topic.encode())
        sock.connect(self._pub_endpoint)
        print("client: subscribed to ZeroMQ topic %s on %s" % (topic, self._pub_endpoint), flush=True)
        while not self._closing:
            if sock.poll(100):
                _, data = sock.recv_multipart()
                # print("client: received message on topic %s (%d bytes)" % (topic, len(data)), flush=True)
                try:
                    callback(protocol.unpack(data))
                except Exception:
                    traceback.print_exc()  # keep receiving even if the callback fails
        sock.close(0)

    def _send(self, msg):
        self._check_connected()
        try:
            self._dealer.send(protocol.pack(msg), zmq.NOBLOCK)
        except zmq.Again:
            pass  # send queue full because the link is down: drop

    def _check_connected(self):
        if not self._ctx:
            raise TCMSError("not connected; call connect() first")
