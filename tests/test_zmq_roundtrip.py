"""End-to-end over real ZeroMQ sockets: TCMSClient <-> GatewayServer <-> VehicleControlUnit."""
import threading
import time

import pytest

from tcms import TCMSClient, TCMSTimeout, protocol
from tcms_core.control.core import VehicleControlUnit
from tcms_core.gateway.server import GatewayServer
from tcms_core.models import Command, VehicleState


def free_port_pair():
    import zmq
    ctx = zmq.Context.instance()
    for port in range(15555, 15655, 2):
        socks = []
        try:
            for p in (port, port + 1):
                s = ctx.socket(zmq.ROUTER)
                s.bind("tcp://127.0.0.1:%d" % p)
                socks.append(s)
            return port
        except zmq.ZMQError:
            continue
        finally:
            for s in socks:
                s.close(0)
    raise RuntimeError("no free ports")


@pytest.fixture
def stack(vcu_cfg):
    vcu = VehicleControlUnit(vcu_cfg)
    vcu.on_vehicle_state(VehicleState())
    lock = threading.Lock()

    def handler(client_id, msg):
        with lock:
            kind = msg["type"]
            if kind == protocol.COMMAND:
                cmd = protocol.validate_command(msg)
                vcu.on_command(client_id, Command(**cmd))
                return None
            ok, reason = vcu.handle_request(kind, msg.get("mode", ""), client_id)
            return {"ok": ok, "reason": reason}

    port = free_port_pair()
    server = GatewayServer("tcp://127.0.0.1:%d" % port, "tcp://127.0.0.1:%d" % (port + 1), handler)
    server.start()
    yield "tcp://127.0.0.1:%d" % port, server, vcu, lock
    server.stop()


def wait_for(predicate, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def test_control_command_and_publish_roundtrip(stack):
    endpoint, server, vcu, lock = stack
    got = []
    with TCMSClient(endpoint) as client:
        client.subscribe("VEHICLE_STATE", got.append)
        client.sensors.subscribe("front_camera", got.append)
        assert client.request_control("MANUAL")

        with TCMSClient(endpoint) as other:
            assert not other.request_control("REMOTE")
            assert other.last_reason == "HELD_BY_MANUAL"

        client.send_command({"traction": 0.3, "brake": 0.0, "direction": "FORWARD"})

        def applied():
            with lock:
                return vcu.step() == Command(0.3, 0.0, "FORWARD")
        assert wait_for(applied)

        # PUB/SUB has a join delay: keep publishing until the client sees data.
        def published():
            server.publish("VEHICLE_STATE", {"speed_mps": 1.0})
            server.publish(protocol.sensor_topic("FRONT_CAMERA"), {"data": b"\xff\xd8"})
            return len(got) >= 2
        assert wait_for(published)
        assert {"speed_mps": 1.0} in got and {"data": b"\xff\xd8"} in got

        assert client.release_control()


def test_invalid_command_is_rejected_client_side(stack):
    endpoint, *_ = stack
    with TCMSClient(endpoint) as client:
        with pytest.raises(ValueError):
            client.send_command({"traction": 2.0, "brake": 0.0, "direction": "FORWARD"})
        with pytest.raises(ValueError):
            client.send_command({"traction": 0.1, "brake": 0.0, "direction": "SIDEWAYS"})


def test_request_sent_before_server_is_up_is_delivered():
    port = free_port_pair()
    endpoint = "tcp://127.0.0.1:%d" % port
    server = GatewayServer(endpoint, "tcp://127.0.0.1:%d" % (port + 1),
                           lambda client_id, msg: {"ok": True, "reason": ""})
    client = TCMSClient(endpoint, timeout=3.0)
    client.connect()
    threading.Timer(0.5, server.start).start()  # server comes up after the request was issued
    try:
        assert client.request_control("MANUAL")
    finally:
        client.close()
        server.stop()


def test_request_times_out_without_server():
    client = TCMSClient("tcp://127.0.0.1:1", timeout=0.3)
    client.connect()
    try:
        with pytest.raises(TCMSTimeout):
            client.request_control("MANUAL")
    finally:
        client.close()
