"""Plain data types shared by the TCMS nodes. No ROS2 imports."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Command:
    speed_mps: float = 0.0


@dataclass(frozen=True)
class VehicleState:
    speed_mps: float = 0.0  # can be negative for reverse
    direction: str = "NEUTRAL"  # FORWARD | REVERSE | NEUTRAL
