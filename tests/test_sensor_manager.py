from tcms_core.sensors import manager


class FakeProcess:
    def __init__(self):
        self.returncode = None

    def poll(self):
        return self.returncode


def test_dead_sensor_is_restarted_and_others_are_left_alone(monkeypatch):
    monkeypatch.setattr(manager, "start", lambda sensor: FakeProcess())
    sensors = [{"name": "A", "type": "camera"}, {"name": "B", "type": "imu"}]
    processes = {s["name"]: manager.start(s) for s in sensors}
    original_a, original_b = processes["A"], processes["B"]

    manager.restart_dead(processes, sensors)
    assert processes["A"] is original_a and processes["B"] is original_b  # all alive

    original_a.returncode = 1  # A crashes
    manager.restart_dead(processes, sensors)
    assert processes["A"] is not original_a and processes["B"] is original_b
