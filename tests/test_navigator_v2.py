"""
Regression tests for Phase 12 navigation stack.

Run:
    uv run pytest tests/test_navigator_v2.py -v
"""

from __future__ import annotations
import time
import sys
import os
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from src.navigator.steering_smoother import SteeringSmoother
from src.planner.planner             import Planner
from src.navigator.sector_runway     import SectorRunway
from src.navigator.sector_cone_zone  import SectorConeZone
from src.navigator.course_navigator  import CourseNavigator


def _make_perception(red_cx=None, yellow_cx=None, gap_center_x=0.0) -> dict:
    cones = []
    if red_cx is not None:
        cones.append({"color": "red",    "cx": red_cx,    "cy": 0.5, "area": 100.0})
    if yellow_cx is not None:
        cones.append({"color": "yellow", "cx": yellow_cx, "cy": 0.5, "area": 100.0})
    return {"cones": cones, "gap_center_x": gap_center_x}


def _make_frame(perception: dict) -> dict:
    return {"perception": perception, "imu": {"pitch": 0.0, "roll": 0.0}}


def test_steering_smoother_rate_limit():
    dt       = 0.05
    smoother = SteeringSmoother(dt=dt)
    max_step = SteeringSmoother.MAX_RATE * dt  # = 0.025

    result = smoother.update(1.0)
    assert result == pytest.approx(max_step, abs=1e-9)

    result2 = smoother.update(1.0)
    assert result2 == pytest.approx(2 * max_step, abs=1e-9)


def test_planner_steers_left_when_red_cone_right():
    planner    = Planner(base_speed=0.7)
    perception = _make_perception(red_cx=0.7)
    _, steer   = planner.plan(perception)
    assert steer < 0.0, f"Expected steer < 0 (left) for red cone at right, got {steer}"


def test_planner_steers_right_when_yellow_cone_left():
    planner    = Planner(base_speed=0.7)
    perception = _make_perception(yellow_cx=-0.7)
    _, steer   = planner.plan(perception)
    assert steer > 0.0, f"Expected steer > 0 (right) for yellow cone at left, got {steer}"


def test_course_navigator_sector_sequence():
    class MockController:
        def drive(self, vy, steer): pass
        def stop(self): pass

    nav = CourseNavigator(controller=MockController(), dt=0.05)
    nav._start_time = time.monotonic() - 12.0

    frame  = _make_frame(_make_perception())
    result = nav.update(frame)
    assert result["sector"] == "ramp", f"Expected 'ramp' at t=12s, got '{result['sector']}'"


def test_cone_zone_amplified_steer():
    perception = _make_perception(red_cx=0.4)
    frame      = _make_frame(perception)

    runway    = SectorRunway()
    cone_zone = SectorConeZone()

    r_runway    = runway.process(frame)
    r_cone_zone = cone_zone.process(frame)

    steer_r = abs(r_runway["steer"])
    steer_c = abs(r_cone_zone["steer"])

    assert steer_c >= steer_r, f"ConeZone steer {steer_c:.3f} should >= Runway {steer_r:.3f}"
    assert steer_c > 0.0, "ConeZone steer should be non-zero for cx=0.4"
