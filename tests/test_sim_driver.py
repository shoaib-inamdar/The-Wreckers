
import pytest
import math
from src.drivers.sim_driver import SimDriver


@pytest.fixture
def sim():
    """Create a fresh SimDriver for every test."""
    return SimDriver()


def test_initial_speed_is_zero(sim):
    assert sim.current_speed_ms == pytest.approx(0.0)


def test_full_power_reaches_cruise_speed(sim):
    from config.settings import CRUISE_SPEED_MS

    sim.set_drive_power(1.0)

    assert sim.current_speed_ms == pytest.approx(
        CRUISE_SPEED_MS,
        rel=0.01
    )


def test_zero_ballast_gives_zero_lean(sim):
    sim.set_ballast_position(0.0)

    assert sim.lean_angle_deg == pytest.approx(
        0.0,
        abs=0.01
    )


def test_full_right_ballast_leans_right(sim):
    sim.set_ballast_position(1.0)

    assert sim.lean_angle_deg > 0.0


def test_shutdown_zeros_speed(sim):
    sim.set_drive_power(0.8)

    sim.shutdown()

    assert sim.current_speed_ms == pytest.approx(0.0)
