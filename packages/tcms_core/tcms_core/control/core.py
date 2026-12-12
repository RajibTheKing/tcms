"""Vehicle control unit logic: who may drive, how hard, and what to do when unsure.

Rules:
  * One client at a time holds control; commands from anyone else are ignored.
  * Control is only granted at standstill. It ends only by release or emergency stop,
    never by another client. The last command stays active until a new one arrives.
  * No holder, no command yet, or stale vehicle state -> brake.
  * Emergency stop works for any client, stays latched and drops control.
    It can only be reset at standstill.
"""
import math
import time

from tcms import protocol

from ..models import Command


def clamp01(value, default):
    if not math.isfinite(value):
        return default
    return min(1.0, max(0.0, value))


class VehicleControlUnit:
    """cfg keys: state_timeout_s, safe_brake, standstill_speed_mps, max_speed_mps"""

    def __init__(self, cfg, clock=time.monotonic):
        self._cfg = cfg
        self._clock = clock
        self._cmd = None  # last command of the holder
        self._state = None  # last vehicle state
        self._state_time = 0.0

        # Readable by the node after every step()
        self.mode = "NONE"  # mode of the client in control
        self.client_id = ""  # client in control
        self.estop = False
        self.source = "SAFE"  # what the command comes from: the mode, SAFE or ESTOP
        self.faults = []

    # --- inputs --------------------------------------------------------------

    def on_vehicle_state(self, state):
        self._state = state
        self._state_time = self._clock()

    def on_command(self, client_id, cmd):
        """Returns False and ignores the command unless client_id is in control."""
        if not self._is_holder(client_id):
            return False
        self._cmd = cmd
        return True

    def handle_request(self, action, mode, client_id):
        """Returns (ok, reason)."""
        if action == protocol.EMERGENCY_STOP:
            self.estop = True
            self._release()
            return True, ""

        if action == protocol.RESET_ESTOP:
            if self.estop and not self._is_stopped():
                return False, "VEHICLE_MOVING"
            self.estop = False
            return True, ""

        if action == protocol.RELEASE_CONTROL:
            if not self._is_holder(client_id):
                return False, "NOT_HOLDER"
            self._release()
            return True, ""

        if action == protocol.REQUEST_CONTROL:
            return self._grant(mode, client_id)

        return False, "UNKNOWN_ACTION"

    def _grant(self, mode, client_id):
        if mode not in protocol.MODES:
            return False, "INVALID_MODE"
        if self.estop:
            return False, "ESTOP_ACTIVE"
        if self.mode != "NONE":
            if self._is_holder(client_id) and mode == self.mode:
                return True, ""  # asking again is fine
            return False, "HELD_BY_" + self.mode
        if not self._is_stopped():
            return False, "VEHICLE_MOVING"
        self.mode = mode
        self.client_id = client_id
        self._cmd = None
        return True, ""

    def _release(self):
        self.mode = "NONE"
        self.client_id = ""
        self._cmd = None

    def _is_holder(self, client_id):
        return self.mode != "NONE" and client_id == self.client_id

    # --- periodic step -------------------------------------------------------

    def step(self):
        """Returns the command for the vehicle. Call at a fixed rate."""
        state_ok = self._state_is_fresh()
        self.faults = [] if state_ok else ["VEHICLE_STATE_STALE"]

        if self.estop:
            self.source = "ESTOP"
            return Command(traction=0.0, brake=1.0, direction="NEUTRAL", emergency_stop=True)

        if self.mode == "NONE" or self._cmd is None or not state_ok:
            self.source = "SAFE"
            return Command(traction=0.0, brake=self._cfg["safe_brake"], direction="NEUTRAL")

        self.source = self.mode
        return self._limit(self._cmd, self._state)

    def _limit(self, cmd, state):
        """Make the client's command safe for the current vehicle state."""
        traction = clamp01(cmd.traction, default=0.0)
        brake = clamp01(cmd.brake, default=1.0)  # invalid brake value -> full brake
        direction = cmd.direction if cmd.direction in protocol.DIRECTIONS else "NEUTRAL"
        moving = state.speed_mps > self._cfg["standstill_speed_mps"]

        if brake > 0.0:
            traction = 0.0  # brake wins
        if moving and direction != state.direction:
            direction = state.direction  # no reversing while moving
            traction = 0.0
        if direction == "NEUTRAL" or state.speed_mps >= self._cfg["max_speed_mps"]:
            traction = 0.0
        return Command(traction, brake, direction)

    def _state_is_fresh(self):
        age = self._clock() - self._state_time
        return self._state is not None and age <= self._cfg["state_timeout_s"]

    def _is_stopped(self):
        return self._state_is_fresh() and self._state.speed_mps <= self._cfg["standstill_speed_mps"]
