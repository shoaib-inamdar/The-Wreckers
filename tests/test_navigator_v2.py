
"""
Regression tests for Phase 12 navigation stack.

Run:
    uv run pytest tests/test_navigator_v2.py -v
"""

from __future__ import annotations

import os
import sys
import time

import pytest

sys.path.insert(
    0,
    os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
)

from src.navigator.steering_smoother import SteeringSmoother
from src.planner.planner import Planner
from src.navigator.sector_runway import SectorRunway
from src.navigator.sector_cone_zone import SectorConeZone
from src.navigator.course_navigator import CourseNavigator



def _make_perception(
    red_cx: float | None = None,
    yellow_cx: float | None = None,
    gap_center_x: float = 0.0,
) -> dict:

    cones = []

    if red_cx is not None:
        cones.append({
            "color": "red",
            "cx": red_cx,
            "cy": 0.5,
            "area": 100.0
        })

    if yellow_cx is not None:
        cones.append({
            "color": "yellow",
            "cx": yellow_cx,
            "cy": 0.5,
            "area": 100.0
        })

    return {
        "cones": cones,
        "gap_center_x": gap_center_x
    }


def _make_frame(perception: dict) -> dict:

    return {
        "perception": perception,
        "imu": {
            "pitch_deg": 0.0
        }
    }



def test_steering_smoother_rate_limit():

    dt = 0.05

    smoother = SteeringSmoother(dt=dt)

    max_step = SteeringSmoother.MAX_RATE * dt

 
    result = smoother.update(1.0)

    assert result == pytest.approx(
        max_step,
        abs=1e-9
    )


    result2 = smoother.update(1.0)

    assert result2 == pytest.approx(
        2 * max_step,
        abs=1e-9
    )
def test_planner_steers_left_when_red_cone_right():

    planner = Planner(base_speed=0.7)

    perception = _make_perception(
        red_cx=0.7
    )

    _, steer = planner.plan(perception)

    assert steer < 0.0, (
        f"Expected left steering, got {steer}"
    )



def test_planner_steers_right_when_yellow_cone_left():

    planner = Planner(base_speed=0.7)

    perception = _make_perception(
        yellow_cx=-0.7
    )

    _, steer = planner.plan(perception)

    assert steer > 0.0, (
        f"Expected right steering, got {steer}"
    )


def test_course_navigator_sector_sequence():

    class MockController:

        def __init__(self):
            self.calls = []

        def drive(self, vy, steer):
            self.calls.append((vy, steer))

    mock_ctrl = MockController()

    nav = CourseNavigator(
        controller=mock_ctrl,
        dt=0.05
    )

 
    nav._start_time = time.monotonic() - 12.0

    frame = _make_frame(
        _make_perception()
    )

    result = nav.update(frame)

    assert result["sector"] == "ramp"

    assert len(mock_ctrl.calls) == 1


def test_cone_zone_amplified_steer():

    perception = _make_perception(
        red_cx=0.4
    )

    frame = _make_frame(perception)

    runway = SectorRunway()

    cone_zone = SectorConeZone()

    result_runway = runway.process(frame)

    result_cone_zone = cone_zone.process(frame)

    steer_runway = abs(
        result_runway["steer"]
    )

    steer_cone_zone = abs(
        result_cone_zone["steer"]
    )

    assert steer_cone_zone >= steer_runway

    assert steer_cone_zone > 0.0


@pytest.mark.parametrize(
    "red_cx",
    [-1.0, -0.7, 0.0, 0.7, 1.0]
)
def test_planner_steering_within_limits(red_cx):

    planner = Planner(base_speed=0.7)

    perception = _make_perception(
        red_cx=red_cx
    )

    _, steer = planner.plan(perception)

    assert -1.0 <= steer <= 1.0


def test_planner_handles_empty_perception():

    planner = Planner(base_speed=0.7)

    perception = _make_perception()

    vy, steer = planner.plan(perception)

    assert vy == pytest.approx(0.7)

    assert -1.0 <= steer <= 1.0

def test_steering_smoother_reset():

    smoother = SteeringSmoother(dt=0.05)

    smoother.update(1.0)

    smoother.reset()

    assert smoother.position == pytest.approx(0.0)
