import time
import pytest
from src.drivers.sim_driver import SimDriver
from src.safety.safety_layer import SafetyLayer,WATCHDOG_MS,MAX_SPEED,JARVIS_MAX_SPEED

def test_send_speeds_accepted_within_limits():
    """Normal speeds within range must be accepted and reach the HAL."""
    hal=SimDriver()
    safety=SafetyLayer(hal)

    result=safety.send_speeds(0.5,-0.3,0.0)

    assert result is True
    assert hal.last_speeds==(0.5,-0.3,0.0)

def test_send_speeds_clamped_to_max():
    """Speeds over the limit must be clamped, not rejected."""
    hal    = SimDriver()
    safety = SafetyLayer(hal)

    safety.send_speeds(1.5, -2.0, 0.8)  

    left, right, back = hal.last_speeds
    assert left  <= MAX_SPEED
    assert right >= -MAX_SPEED   
    assert back  <= MAX_SPEED


def test_jarvis_mode_uses_lower_speed_cap():
    """In JARVIS mode, speeds must be capped at JARVIS_MAX_SPEED, not MAX_SPEED."""
    hal    = SimDriver()
    safety = SafetyLayer(hal)

    safety.send_speeds(1.0, 1.0, 1.0, jarvis_mode=True)

    left, right, back = hal.last_speeds
    assert left  <= JARVIS_MAX_SPEED
    assert right <= JARVIS_MAX_SPEED
    assert back  <= JARVIS_MAX_SPEED


def test_emergency_stop_zeroes_motors_and_latches():
    """After emergency_stop(), motors must be zero and further commands must be blocked."""
    hal    = SimDriver()
    safety = SafetyLayer(hal)

    safety.send_speeds(0.5, 0.5, 0.5)
    safety.emergency_stop()


    assert hal.last_speeds == (0.0, 0.0, 0.0)

    result = safety.send_speeds(0.5, 0.5, 0.5)
    assert result is False
    assert hal.last_speeds == (0.0, 0.0, 0.0)   


def test_reset_clears_latch_and_allows_commands():
    """After reset(), commands must be accepted again."""
    hal    = SimDriver()
    safety = SafetyLayer(hal)

    safety.emergency_stop()
    safety.reset()

    result = safety.send_speeds(0.3, 0.3, 0.3)
    assert result is True