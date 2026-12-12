import pytest

from tcms_core.control.core import VehicleControlUnit
from tcms_core.models import Command, VehicleState


class FakeClock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


@pytest.fixture
def clock():
    return FakeClock()


@pytest.fixture
def vcu(vcu_cfg, clock):
    unit = VehicleControlUnit(vcu_cfg, clock)
    unit.on_vehicle_state(VehicleState())  # stopped
    return unit


def feed_state(unit, speed, direction="FORWARD"):
    unit.on_vehicle_state(VehicleState(speed_mps=speed, direction=direction))


def test_command_from_non_holder_is_ignored(vcu):
    assert vcu.handle_request("REQUEST_CONTROL", "MANUAL", "a") == (True, "")
    assert not vcu.on_command("b", Command(speed_mps=0.5))
    out = vcu.step()
    assert out.speed_mps == 0.0 and vcu.source == "SAFE"


def test_holder_command_is_applied(vcu):
    vcu.handle_request("REQUEST_CONTROL", "MANUAL", "a")
    assert vcu.on_command("a", Command(speed_mps=0.5))
    assert vcu.step() == Command(speed_mps=0.5)
    assert vcu.mode == "MANUAL" and vcu.source == "MANUAL"


def test_no_preemption_and_no_grant_while_moving(vcu_cfg, clock):
    unit = VehicleControlUnit(vcu_cfg, clock)
    feed_state(unit, 3.0)
    assert unit.handle_request("REQUEST_CONTROL", "MANUAL", "a") == (False, "VEHICLE_MOVING")
    feed_state(unit, 0.0)
    assert unit.handle_request("REQUEST_CONTROL", "MANUAL", "a")[0]
    assert unit.handle_request("REQUEST_CONTROL", "AUTONOMOUS", "b") == (False, "HELD_BY_MANUAL")


def test_last_command_stays_active_without_timeout(vcu, clock):
    vcu.handle_request("REQUEST_CONTROL", "MANUAL", "a")
    vcu.on_command("a", Command(speed_mps=0.5))
    for _ in range(3):
        clock.t += 60.0  # holder silent for minutes: nothing changes
        feed_state(vcu, 2.0)
        assert vcu.step() == Command(speed_mps=0.5)
        assert vcu.mode == "MANUAL" and vcu.faults == []


def test_holder_without_first_command_brakes(vcu, vcu_cfg):
    vcu.handle_request("REQUEST_CONTROL", "MANUAL", "a")
    out = vcu.step()
    assert out.speed_mps == 0.0 and vcu.source == "SAFE"


def test_stale_vehicle_state_brakes(vcu, clock):
    vcu.handle_request("REQUEST_CONTROL", "MANUAL", "a")
    vcu.on_command("a", Command(speed_mps=0.5))
    clock.t += 0.6  # vehicle state older than 0.5 s
    out = vcu.step()
    assert out.speed_mps == 0.0 and "VEHICLE_STATE_STALE" in vcu.faults


def test_emergency_stop_latches_drops_control_and_resets_only_at_standstill(vcu):
    vcu.handle_request("REQUEST_CONTROL", "MANUAL", "a")
    assert vcu.handle_request("EMERGENCY_STOP", "", "anyone")[0]
    out = vcu.step()
    assert out.speed_mps == 0.0 and vcu.mode == "NONE"
    assert vcu.handle_request("REQUEST_CONTROL", "MANUAL", "a") == (False, "ESTOP_ACTIVE")
    feed_state(vcu, 2.0)
    assert vcu.handle_request("RESET_ESTOP", "", "a") == (False, "VEHICLE_MOVING")
    feed_state(vcu, 0.0)
    assert vcu.handle_request("RESET_ESTOP", "", "a")[0]
    assert vcu.handle_request("REQUEST_CONTROL", "MANUAL", "a")[0]
