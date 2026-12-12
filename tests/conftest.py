import pytest


@pytest.fixture
def vcu_cfg():
    return {
        "state_timeout_s": 0.5,
        "safe_brake": 0.5,
        "standstill_speed_mps": 0.1,
        "max_speed_mps": 10.0,
    }
