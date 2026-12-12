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
        traction, brake = (0.0, 1.0) if cmd.emergency_stop else (cmd.traction, cmd.brake)

        if self._speed <= 0.001:
            self._direction = cmd.direction  # the direction can only change when stopped
        driving = cmd.direction == self._direction and cmd.direction != "NEUTRAL"
        thrust = traction * self._max_accel if driving else 0.0
        slowdown = brake * self._max_brake + self._drag
        self._speed = max(0.0, self._speed + (thrust - slowdown) * dt)

        return VehicleState(self._speed, self._direction, traction, brake, cmd.emergency_stop)
