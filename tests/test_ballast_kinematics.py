import math
import pytest
from src.controller.ballast_kinematics import BallastKinematics


@pytest.fixture
def kin():
    return BallastKinematics()


def test_zero_steer_zero_lean(kin):
    assert kin.lean_angle_rad(0.0) == pytest.approx(0.0)


def test_full_steer_gives_max_lean(kin):
    phi = kin.lean_angle_rad(1.0)
    # From design doc: about 7.3° at full travel with real mass estimate
    assert 5.0 < math.degrees(phi) < 12.0


def test_yaw_rate_zero_when_stopped(kin):
    assert kin.yaw_rate(0.0, 0.5) == pytest.approx(0.0)


def test_turn_radius_at_full_ballast(kin):
    r = kin.turn_radius(1.0)
    # Design doc says ~2.3–2.6 m minimum
    assert 1.5 < r < 4.0
