import math
import pytest
from src.controller.kinematics import Kinematics


def test_forward_motion_back_wheel_near_zero():
    """
    Pure forward motion (vy > 0, vx=0, ωz=0):
    Back wheel (θ=90°) contributes vy·cos(90°) = 0 → near zero.
    """
    k = Kinematics()
    w_B, w_L, w_R = k.compute(vx=0.0, vy=1.0, omega_z=0.0)

    assert abs(w_B) < 0.01, "Back wheel should contribute ~0 to pure forward motion"


def test_forward_motion_left_right_opposite_signs():
    """
    Pure forward motion: L and R wheels must spin in opposite directions.
    """
    k = Kinematics()
    w_B, w_L, w_R = k.compute(vx=0.0, vy=1.0, omega_z=0.0)

    assert w_L * w_R < 0, "L and R wheels must have opposite signs for forward motion"


def test_pure_rotation_all_wheels_same_sign():
    """
    Pure rotation (ωz ≠ 0, vx=0, vy=0): all wheels must have the same sign.
    """
    k = Kinematics()
    w_B, w_L, w_R = k.compute(vx=0.0, vy=0.0, omega_z=1.0)

    # All positive (CCW rotation)
    assert w_B > 0 and w_L > 0 and w_R > 0, "All wheels same direction for pure rotation"


def test_normalise_clamps_to_one():
    """
    normalise() must keep all values in the range -1.0 to +1.0.
    """
    k = Kinematics()
    # Very high speed to force normalisation
    w_B, w_L, w_R = k.compute(vx=0.0, vy=100.0, omega_z=0.0)
    n_B, n_L, n_R = k.normalise(w_B, w_L, w_R)

    for n in (n_B, n_L, n_R):
        assert -1.0 <= n <= 1.0, f"Normalised speed {n} is out of range!"

        