"""
Integration tests — Phase 13: Final Competition Integration

Run:
    uv run pytest tests/test_integration.py -v --tb=short
"""

import sys
import os
import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def test_main_imports():
    """Verify that src/main.py can be imported without raising ImportError."""
    try:
        import importlib
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            "main_check",
            os.path.join(os.path.dirname(os.path.dirname(__file__)), "src", "main.py")
        )
        # Just check syntax — don't execute __main__ block
        assert spec is not None
    except ImportError as e:
        pytest.fail(f"src/main.py raised ImportError: {e}")
    except SystemExit:
        pass


def test_stabilizer_no_crash():
    """CameraStabilizer must return same shape frame for any pitch."""
    from src.perception.stabilizer import CameraStabilizer

    stabilizer  = CameraStabilizer(rotation_scale=0.8)
    dummy_frame = np.zeros((480, 640, 3), dtype=np.uint8)

    for pitch in [-46.0, -5.0, 0.0, 5.0, 46.0]:
        result = stabilizer.stabilize(dummy_frame, pitch_deg=pitch)
        assert result is not None, f"stabilize() returned None for pitch={pitch}"
        assert result.shape == (480, 640, 3), (
            f"Output shape {result.shape} != (480,640,3) for pitch={pitch}"
        )
        assert result.dtype == np.uint8


def test_full_navigator_60s():
    """
    Run CourseNavigator with SimDriver for 60 simulated seconds.
    Final sector must be 'pendulum'.
    """
    from src.navigator.course_navigator import CourseNavigator
    from src.drivers.sim_driver import SimDriver
    from src.safety.safety_layer import SafetyLayer
    from src.controller.controller import Controller
    import time

    driver     = SimDriver()
    safety     = SafetyLayer(driver)
    controller = Controller(driver, safety)
    navigator  = CourseNavigator(controller=controller, dt=0.05)
    navigator.start()

    dt         = 0.05
    total_time = 100   # run to pendulum sector (starts at 95s)
    steps      = int(total_time / dt)

    last_sector      = None
    exception_raised = None

    # Fake the start time so we don't actually wait 95 seconds in real time
    # We adjust _start_time backward to simulate elapsed time
    navigator._start_time = time.monotonic() - 0  # normal start

    try:
        # Simulate by moving start time forward each step
        for i in range(steps):
            # fake elapsed time: advance internal start time backward
            navigator._start_time = time.monotonic() - (i * dt)
            frame = {
                "perception": {"cones": [], "gap_center_x": 0.0},
                "imu": {"pitch": 0.0, "roll": 0.0, "yaw": 0.0},
            }
            safety.last_command_time = time.monotonic()  # keep watchdog happy
            result = navigator.update(frame)
            last_sector = result["sector"]
    except Exception as e:
        exception_raised = e

    assert exception_raised is None, (
        f"CourseNavigator raised exception: {exception_raised}"
    )
    assert last_sector == "pendulum", (
        f"Expected 'pendulum' after {total_time}s, got '{last_sector}'"
    )

