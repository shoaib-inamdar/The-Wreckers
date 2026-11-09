from src.planner.planner import Planner, CAUTIOUS_SPEED, NORMAL_SPEED
from src.perception.result import PerceptionResult, ConeDetection


def test_no_cones_returns_cautious_straight():
    """No cones → drive slowly straight."""
    planner = Planner()
    result  = PerceptionResult()   # empty — no cones

    vy, steer = planner.plan(result)

    assert vy == CAUTIOUS_SPEED
    assert steer == 0.0


def test_centred_gap_returns_zero_steer():
    """When the gap is exactly centred, steering must be zero."""
    planner = Planner()

    # Two cones, perfectly symmetrical
    cones = [
        ConeDetection(cx=200, cy=240, area=500, side="left"),
        ConeDetection(cx=440, cy=240, area=500, side="right"),
    ]
    result = PerceptionResult(
        cones=cones,
        gap_centre_x=320,   # exactly centred
        gap_width=240,
    )

    vy, steer = planner.plan(result)

    assert steer == 0.0
    assert vy == NORMAL_SPEED