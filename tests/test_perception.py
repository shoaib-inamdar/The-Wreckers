import numpy
import cv2
import pytest
from pathlib import Path
from src.drivers.sim_driver import SimDriver
from src.perception.perception import Perception, IMAGE_CENTRE_X, HSV_LOWER,HSV_UPPER
from src.perception.result import PerceptionResult

def _make_perception():
    """Build a fresh Perception wired to a SimDriver."""
    hal  = SimDriver()
    return Perception(hal), hal


def test_black_frame_returns_default_result():
    """
    SimDriver gives a black frame → no orange pixels → no cones.
    gap_centre_x must default to IMAGE_CENTRE_X (drive straight).
    """
    perc, _ = _make_perception()
    result   = perc.process()

    assert isinstance(result, PerceptionResult)
    assert result.cones_detected is False
    assert result.gap_centre_x == IMAGE_CENTRE_X
    assert result.gap_width == 0


def test_colour_filter_detects_orange_pixels():
    """
    A frame containing one bright-orange rectangle must produce
    a non-empty mask (some white pixels).
    """
    perc, _ = _make_perception()

    frame = numpy.zeros((480, 640, 3), dtype=numpy.uint8)
    # BGR orange: B=0, G=100, R=255  (a rough orange in BGR)
    # BGR orange that falls within HSV_LOWER/HSV_UPPER: hue ~11, sat=255, val=255
    frame[100:300, 200:400] = [0, 128, 255]

    mask = perc._colour_filter(frame)

    assert mask.max() == 255
    assert mask.sum() > 0


def test_steering_error_is_zero_when_centred():
    """
    steering_error must be 0 when gap_centre_x equals image centre.
    """
    result = PerceptionResult(gap_centre_x=IMAGE_CENTRE_X)
    assert result.steering_error == 0


def test_steering_error_is_negative_when_gap_is_left():
    """
    When the gap is left of centre, steering_error must be negative
    (planner should steer left to re-centre).
    """
    result = PerceptionResult(gap_centre_x=200)   # 200 < 320 → left
    assert result.steering_error < 0


def test_real_cone_image_detects_at_least_one_cone():
    """
    A real photo of a cone must produce at least one detection.
    Skip this test if the photo is not present yet.
    """
    image_path = Path("tests/data/cone_test.png")

    if not image_path.exists():
        pytest.skip("cone_test.jpg not present — add a photo and re-run")

    frame = cv2.imread(str(image_path)) 
    perc, _ = _make_perception()
    cones    = perc._detect_cones(perc._colour_filter(frame))

    assert len(cones) >= 1, (
        "No cones detected in cone_test.jpg — "
        "check that the cone is orange and adjust HSV_LOWER/HSV_UPPER if needed"
    )