"""ZeroMQ server for the top-layer modules. No ROS2 imports.

A ROUTER socket receives requests and commands (served by its own thread), a PUB
socket publishes vehicle state and sensor data. A client's ZeroMQ identity is its
client_id. publish() must be called from one thread only (the node's main thread).
"""
import threading

import zmq

from tcms import protocol


class GatewayServer:
    def __init__(self, router_bind, pub_bind, handler):
        """handler(client_id, msg) -> reply dict, or None if there is nothing to reply."""
        self._router_bind = router_bind
        self._pub_bind = pub_bind
        self._handler = handler
        self._thread = None
        self._stopping = False

    def start(self):
        self._ctx = zmq.Context()
        self._router = self._ctx.socket(zmq.ROUTER)
        self._router.setsockopt(zmq.LINGER, 0)
        self._router.bind(self._router_bind)
        self._pub = self._ctx.socket(zmq.PUB)
        self._pub.setsockopt(zmq.LINGER, 0)
        self._pub.setsockopt(zmq.SNDHWM, 20)  # a slow subscriber loses data instead of stalling us
        self._pub.bind(self._pub_bind)
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()

    def stop(self):
        self._stopping = True
        self._thread.join()
        self._router.close(0)
        self._pub.close(0)
        self._ctx.term()

    def publish(self, topic, payload):
        try:
            self._pub.send_multipart([topic.encode(), protocol.pack(payload)], zmq.NOBLOCK)
        except zmq.Again:
            pass

    def _serve(self):
        while not self._stopping:
            if not self._router.poll(100):
                continue
            identity, data = self._router.recv_multipart()
            try:
                msg = protocol.unpack(data)
                reply = self._handler(identity.hex(), msg)
            except Exception:
                msg, reply = {}, {"ok": False, "reason": "BAD_REQUEST"}
            if reply is not None:
                reply["id"] = msg.get("id")
                self._router.send_multipart([identity, protocol.pack(reply)])
