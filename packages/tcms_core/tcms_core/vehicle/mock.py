"""Simulated vehicle: a simple 1-D model, so the whole stack runs without Gazebo."""
import time

from ..models import Command, VehicleState


class MockBackend:
    def __init__(self, max_accel, max_brake, drag):
        self._max_accel = max_accel
        self._max_brake = max_brake
        self._drag = drag
        self._cmd = Command()
        self._speed = 0.0
        self._direction = "NEUTRAL"
        self._time = time.monotonic()

    def apply(self, cmd):
        self._cmd = cmd

    def read_state(self):
        now = time.monotonic()
        dt = min(now - self._time, 0.2)
        self._time = now

        cmd = self._cmd
        target = cmd.speed_mps  # can be negative for reverse

        # Direction follows the sign of the current speed
        if self._speed > 0.001:
            self._direction = "FORWARD"
        elif self._speed < -0.001:
            self._direction = "REVERSE"
        else:
            self._direction = "NEUTRAL"

        # Approach target speed (can be negative for reverse)
        if target > self._speed:
            self._speed = min(target, self._speed + self._max_accel * dt)
        elif target < self._speed:
            self._speed = max(target, self._speed - self._max_brake * dt)
        else:
            # Drag slows toward zero
            if self._speed > 0:
                self._speed = max(0.0, self._speed - self._drag * dt)
            elif self._speed < 0:
                self._speed = min(0.0, self._speed + self._drag * dt)

        return VehicleState(self._speed, self._direction)
