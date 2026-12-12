import types

import pytest

from tcms_core.models import Command
from tcms_core.monitoring.health import evaluate
from tcms_core.ros import conversions
from tcms_core.vehicle import mock
from tcms_core.vehicle.mock import MockBackend


@pytest.fixture
def backend(monkeypatch):
    now = [0.0]
    monkeypatch.setattr(mock.time, "monotonic", lambda: now[0])
    backend = MockBackend(max_accel=0.8, max_brake=1.2, drag=0.05)
    backend.now = now
    return backend


def run(backend, cmd, seconds, dt=0.02):
    backend.apply(cmd)
    state = None
    for _ in range(int(seconds / dt)):
        backend.now[0] += dt
        state = backend.read_state()
    return state


def test_mock_vehicle_accelerates_and_brakes(backend):
    moving = run(backend, Command(1.0, 0.0, "FORWARD"), 3.0)
    assert moving.speed_mps > 1.0 and moving.direction == "FORWARD"
    stopped = run(backend, Command(0.0, 1.0, "FORWARD"), 5.0)
    assert stopped.speed_mps == 0.0


def test_mock_emergency_stop_overrides_traction(backend):
    run(backend, Command(1.0, 0.0, "FORWARD"), 3.0)
    state = run(backend, Command(1.0, 0.0, "FORWARD", emergency_stop=True), 5.0)
    assert state.speed_mps == 0.0 and state.emergency_stop


def test_health_evaluation():
    assert evaluate(0.1, 0.1, [], False, 0.5) == ("OK", [])
    health, faults = evaluate(None, 0.9, ["SOME_FAULT"], True, 0.5)
    assert health == "FAULT"
    assert faults == ["VEHICLE_STATE_STALE", "VCU_STALE", "SOME_FAULT", "EMERGENCY_STOP"]


def test_image_to_jpeg_handles_row_padding():
    pytest.importorskip("cv2")
    width, height, step = 4, 3, 16  # 12 bytes of pixels + 4 bytes padding per row
    jpeg = conversions.image_to_jpeg(bytes(step * height), height, width, step, "rgb8")
    assert jpeg[:2] == b"\xff\xd8"
    with pytest.raises(ValueError):
        conversions.image_to_jpeg(b"", 1, 1, 1, "16UC1")


def test_imu_conversion():
    v = lambda x, y, z: types.SimpleNamespace(x=x, y=y, z=z)
    msg = types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=1, nanosec=500_000_000)),
        orientation=types.SimpleNamespace(x=0, y=0, z=0, w=1),
        angular_velocity=v(1, 2, 3), linear_acceleration=v(4, 5, 6))
    d = conversions.imu_to_dict(msg)
    assert d["stamp"] == 1.5 and d["orientation"] == [0, 0, 0, 1] and d["linear_acceleration"] == [4, 5, 6]
