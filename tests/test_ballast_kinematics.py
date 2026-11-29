
import math
import pytest

from src.controller.ballast_kinematics import BallastKinematics


@pytest.fixture
def kin():
    """Create BallastKinematics instance."""
    return BallastKinematics()


def test_zero_steer_zero_lean(kin):
    """Zero ballast should produce zero lean."""

    assert kin.lean_angle_rad(0.0) == pytest.approx(0.0)


def test_full_steer_gives_max_lean(kin):
    """Full ballast travel should produce maximum lean."""

    phi = kin.lean_angle_rad(1.0)
    assert 5.0 < math.degrees(phi) < 12.0

def test_yaw_rate_zero_when_stopped(kin):
    """No forward speed means no yaw rotation."""

    assert kin.yaw_rate(0.0, 0.5) == pytest.approx(0.0)

def test_turn_radius_at_full_ballast(kin):
    """Check minimum turning radius."""

    r = kin.turn_radius(1.0)
    assert 1.5 < r < 4.0
