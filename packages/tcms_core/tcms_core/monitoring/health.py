"""Vehicle health evaluation. No ROS2 imports."""


def evaluate(control_faults, emergency_stop):
    """Returns (health, faults)."""
    faults = []
    for fault in control_faults:
        if fault not in faults:
            faults.append(fault)
    if emergency_stop:
        faults.append("EMERGENCY_STOP")

    health = "FAULT" if faults else "OK"
    return health, faults
