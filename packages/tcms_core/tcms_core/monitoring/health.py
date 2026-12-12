"""Vehicle health evaluation. No ROS2 imports."""


def evaluate(vehicle_age_s, control_age_s, control_faults, emergency_stop, timeout_s):
    """Ages are the seconds since the last message, or None if nothing was received yet.

    Returns (health, faults)."""
    faults = []
    if vehicle_age_s is None or vehicle_age_s > timeout_s:
        faults.append("VEHICLE_STATE_STALE")
    if control_age_s is None or control_age_s > timeout_s:
        faults.append("VCU_STALE")
    for fault in control_faults:
        if fault not in faults:
            faults.append(fault)
    if emergency_stop:
        faults.append("EMERGENCY_STOP")

    health = "FAULT" if faults else "OK"
    return health, faults
