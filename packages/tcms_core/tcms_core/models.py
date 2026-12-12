"""Plain data types shared by the TCMS nodes. No ROS2 imports."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Command:
    traction: float = 0.0  # 0..1
    brake: float = 0.0  # 0..1
    direction: str = "NEUTRAL"  # FORWARD | REVERSE | NEUTRAL
    emergency_stop: bool = False


@dataclass(frozen=True)
class VehicleState:
    speed_mps: float = 0.0  # magnitude, direction is separate
    direction: str = "NEUTRAL"
    traction: float = 0.0
    brake: float = 0.0
    emergency_stop: bool = False
