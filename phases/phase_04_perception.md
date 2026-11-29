# 👁️ Phase 4 — Perception: Cone Detection with OpenCV

> **Stop after this phase and tell me "Phase 4 done!" when finished!**

---

## 🎯 Goal

Give the robot its first sense of sight — detecting orange cones from a camera frame.

By the end of this phase:
- A `Perception` class reads frames from the HAL and processes them
- Orange cones are detected using HSV colour thresholds in OpenCV
- Left and right cone pairs are matched and the gap centre is estimated
- The result is a clean `PerceptionResult` dataclass the planner can use
- 5 unit tests pass — including a test on a real cone photo you will drop in

---

## 🤔 What Is Perception?

In robotics, **perception** is the step where raw sensor data (a camera frame) is turned into something the robot's brain can reason about ("there is a cone 1.2 m to my left").

The Wrecking Ball's perception pipeline has three jobs:

```
Raw camera frame (480×640 RGB)
            │
            ▼
  ┌─────────────────────┐
  │   Colour filter      │  Convert to HSV, mask orange pixels
  └──────────┬──────────┘
             │
             ▼
  ┌─────────────────────┐
  │   Blob detection     │  Find contours, filter by size and shape
  └──────────┬──────────┘
             │
             ▼
  ┌─────────────────────┐
  │   Gap estimation     │  Pair left/right cones, find centre of gap
  └──────────┬──────────┘
             │
             ▼
  PerceptionResult(cones=[...], gap_centre_x=320, gap_width=250)
```

The planner receives a `PerceptionResult` and uses `gap_centre_x` to decide which direction to steer.

---

## 🧠 Three Concepts to Understand First

### 1. Why HSV Instead of RGB?

RGB mixes colour and brightness together. A dark-orange shadow and a bright-orange cone in sunlight look very different in RGB — but in HSV (Hue, Saturation, Value), they both have almost the same **Hue** (the colour angle). Filtering on Hue alone makes your colour detection robust to lighting changes.

```
RGB orange:  (255, 140, 0)   — changes dramatically with lighting
HSV orange:  Hue ~10–25°     — stays roughly the same under different lighting
```

### 2. What Is a Contour?

After the colour filter creates a black-and-white mask (orange pixels = white, everything else = black), OpenCV's `findContours()` traces the outline of each white blob. Each contour is a list of pixel coordinates forming a closed shape.

You then filter contours by:
- **Area** — tiny specks are noise, real cones have a minimum area
- **Aspect ratio** — cones are roughly 2× taller than they are wide

### 3. What Is a PerceptionResult?

A `PerceptionResult` is a simple data container (a Python `dataclass`) that the perception module fills in and hands to the planner. The planner never touches OpenCV — it only reads `PerceptionResult`.

```
PerceptionResult
├── cones:         list of (cx, cy, area) — pixel coords of each detected cone
├── gap_centre_x:  int   — x pixel of the midpoint between left and right cones
│                          (image centre = 320 → driving straight)
├── gap_width:     int   — width of the gap in pixels (wider = more room)
└── raw_mask:      ndarray | None — the HSV mask (useful for debugging)
```

---

## 🏗️ Folder Structure After This Phase

```
The-Wreckers/
├── src/
│   └── perception/
│       ├── __init__.py              ← already exists
│       ├── perception.py            ← NEW: Perception class
│       └── result.py                ← NEW: PerceptionResult dataclass
└── tests/
    ├── data/
    │   └── cone_test.jpg            ← NEW: drop a real cone photo here
    ├── test_sim_driver.py           ✅ passing
    ├── test_safety_layer.py         ✅ passing (after fixes)
    ├── test_mode_machine.py         ✅ passing (after fixes)
    └── test_perception.py           ← NEW: 5 perception tests
```

---

## 🪜 Step-by-Step Instructions

---

### Step 1 — Install OpenCV

```bash
uv add opencv-python-headless
```

> We use `opencv-python-headless` (not `opencv-python`) because the headless version has no GUI dependencies — it runs fine on a Pi with no display, and faster to install.

**Verify:**
```bash
uv run python -c "import cv2; print('OpenCV version:', cv2.__version__)"
```

---

### Step 2 — Create `src/perception/result.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

from dataclasses import dataclass, field
import numpy

@dataclass
class ConeDetection:
    """A single detected cone in the camera frame."""
    cx:   int    # centre x pixel
    cy:   int    # centre y pixel
    area: float  # contour area in pixels² (bigger = closer)
    side: str    # "left" or "right" (relative to image centre)

@dataclass
class PerceptionResult:
    """
    Everything the planner needs from one camera frame.
    Produced by Perception.process(), consumed by the Planner.
    """
    cones:        list[ConeDetection] = field(default_factory=list)
    gap_centre_x: int   = 320    # default = image centre (drive straight)
    gap_width:    int   = 0      # 0 means no gap detected
    raw_mask:     numpy.ndarray | None = field(default=None, repr=False)

    @property
    def cones_detected(self) -> bool:
        """True if at least one cone was found."""
        return len(self.cones) > 0

    @property
    def steering_error(self) -> int:
        """
        How far off-centre the gap is, in pixels.
        Negative = gap is left of centre → steer left.
        Positive = gap is right of centre → steer right.
        Zero = perfectly centred.
        Image width is 640, so centre is at x=320.
        """
        IMAGE_CENTRE_X = 320
        return self.gap_centre_x - IMAGE_CENTRE_X
```

---

### Step 3 — Create `src/perception/perception.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

import cv2
import numpy
from src.hal.interface import HardwareInterface
from src.perception.result import ConeDetection, PerceptionResult

# ── Tuning constants (adjust these once real cone photos are tested) ─────────
# HSV hue range for orange cones.
# Hue in OpenCV is 0–180 (not 0–360). Orange is roughly hue 5–25.
HSV_LOWER = numpy.array([5,  120, 80])   # [hue_min, sat_min, val_min]
HSV_UPPER = numpy.array([25, 255, 255])  # [hue_max, sat_max, val_max]

MIN_CONE_AREA    = 300    # pixels² — smaller blobs are noise
MAX_ASPECT_RATIO = 4.0   # height/width — very thin shapes are not cones
IMAGE_WIDTH      = 640
IMAGE_HEIGHT     = 480
IMAGE_CENTRE_X   = IMAGE_WIDTH // 2   # = 320


class Perception:
    """
    Reads camera frames from the HAL and detects orange cones.
    Produces a PerceptionResult for the Planner to consume.
    """

    def __init__(self, hal: HardwareInterface):
        self.hal = hal

    def process(self) -> PerceptionResult:
        """
        Run one full perception cycle.
        Returns a PerceptionResult (empty/default if no frame or no cones).

        Steps:
        1. frame = self.hal.get_camera_frame()
           If frame is None: return PerceptionResult()   ← empty result

        2. mask = self._colour_filter(frame)

        3. cones = self._detect_cones(mask)

        4. gap_centre_x, gap_width = self._estimate_gap(cones)

        5. return PerceptionResult(
               cones=cones,
               gap_centre_x=gap_centre_x,
               gap_width=gap_width,
               raw_mask=mask,
           )
        """

    def _colour_filter(self, frame: numpy.ndarray) -> numpy.ndarray:
        """
        Convert to HSV and threshold for orange pixels.
        Returns a binary mask: 255 = orange pixel, 0 = everything else.

        Steps:
        1. hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
           # Note: OpenCV reads images as BGR, not RGB!
           # If your frame comes from the camera as RGB, use COLOR_RGB2HSV instead.

        2. mask = cv2.inRange(hsv, HSV_LOWER, HSV_UPPER)
           # inRange() sets each pixel to 255 if it falls between the bounds, else 0.

        3. Apply morphological operations to clean up noise:
           kernel = numpy.ones((5, 5), numpy.uint8)
           mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  kernel)  ← removes small specks
           mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  ← fills small holes

        4. return mask
        """

    def _detect_cones(self, mask: numpy.ndarray) -> list[ConeDetection]:
        """
        Find contours in the mask and filter to cone-shaped blobs.
        Returns a list of ConeDetection objects.

        Steps:
        1. contours, _ = cv2.findContours(
               mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
           )
           # RETR_EXTERNAL = only outer contours (ignore holes)

        2. cones = []
           For each contour:
               a. area = cv2.contourArea(contour)
                  If area < MIN_CONE_AREA: skip (too small, it's noise)

               b. x, y, w, h = cv2.boundingRect(contour)
                  aspect = h / w  (height divided by width)
                  If aspect > MAX_ASPECT_RATIO: skip (too thin, not a cone)

               c. cx = x + w // 2   ← centre x of bounding box
                  cy = y + h // 2   ← centre y of bounding box
                  side = "left" if cx < IMAGE_CENTRE_X else "right"

               d. cones.append(ConeDetection(cx=cx, cy=cy, area=area, side=side))

        3. return cones
        """

    def _estimate_gap(
        self, cones: list[ConeDetection]
    ) -> tuple[int, int]:
        """
        Find the gap between the leftmost and rightmost cone.
        Returns (gap_centre_x, gap_width).

        Steps:
        1. If no cones: return (IMAGE_CENTRE_X, 0)
           ← no cones visible → assume centre is straight ahead

        2. left_cones  = [c for c in cones if c.side == "left"]
           right_cones = [c for c in cones if c.side == "right"]

        3. If only left cones (no right):
               gap_centre_x = right edge of leftmost cone + some margin
               Rough estimate: take the rightmost of the left cones,
               set gap_centre_x = that cone's cx + 150
               gap_width = 0  (we don't know where the right wall is)
               return (gap_centre_x, gap_width)

           If only right cones (no left):
               Symmetric: take the leftmost of the right cones,
               gap_centre_x = that cone's cx - 150
               gap_width = 0
               return (gap_centre_x, gap_width)

        4. Both sides present:
               right_bound = min(c.cx for c in right_cones)
                             ← innermost right cone (closest to centre)
               left_bound  = max(c.cx for c in left_cones)
                             ← innermost left cone (closest to centre)
               gap_centre_x = (left_bound + right_bound) // 2
               gap_width    = right_bound - left_bound
               return (gap_centre_x, gap_width)
        """
```

> ⚠️ **Watch out:** OpenCV loads images as **BGR** (Blue, Green, Red), not RGB. When converting to HSV always use `cv2.COLOR_BGR2HSV`. If you accidentally use `COLOR_RGB2HSV` on a BGR image your colour thresholds will be completely wrong.

**Verify the full pipeline on a black frame:**
```bash
uv run python -c "
from src.drivers.sim_driver import SimDriver
from src.perception.perception import Perception

hal  = SimDriver()
perc = Perception(hal)
result = perc.process()

print('Cones detected:', result.cones_detected)
print('Gap centre x:  ', result.gap_centre_x)
print('Steering error:', result.steering_error)
print('Mask shape:    ', result.raw_mask.shape)
"
```

Expected (black frame → no cones → defaults):
```
Cones detected: False
Gap centre x:   320
Steering error: 0
Mask shape:     (480, 640)
```

---

### Step 4 — Get a Real Cone Test Image

Take or find a photo of an orange traffic cone (or any orange cone) and save it as:

```
tests/data/cone_test.jpg
```

> 💡 Tips for a good test image:
> - The cone should be clearly orange, not in deep shadow
> - Plain background is easier to start with
> - A quick phone photo works fine — it doesn't have to be from a robot camera

If you can't take one right now, download any free orange cone image from the web and save it there.

---

### Step 5 — Write `tests/test_perception.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

import numpy
import cv2
import pytest
from pathlib import Path
from src.drivers.sim_driver import SimDriver
from src.perception.perception import Perception, IMAGE_CENTRE_X, HSV_LOWER, HSV_UPPER
from src.perception.result import PerceptionResult


# ── Helper ───────────────────────────────────────────────────────────────────

def _make_perception():
    """Build a fresh Perception wired to a SimDriver."""
    hal  = SimDriver()
    return Perception(hal), hal


# ── Tests ────────────────────────────────────────────────────────────────────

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

    # Create a small test frame: all black with one orange rectangle
    frame = numpy.zeros((480, 640, 3), dtype=numpy.uint8)
    # BGR orange: B=0, G=100, R=255  (a rough orange in BGR)
    frame[100:300, 200:400] = [0, 100, 255]

    mask = perc._colour_filter(frame)

    # At least some pixels should be white (detected as orange)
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
    image_path = Path("tests/data/cone_test.jpg")

    if not image_path.exists():
        pytest.skip("cone_test.jpg not present — add a photo and re-run")

    # Load image and feed it through perception
    frame = cv2.imread(str(image_path))   # loads as BGR
    perc, _ = _make_perception()
    cones    = perc._detect_cones(perc._colour_filter(frame))

    assert len(cones) >= 1, (
        "No cones detected in cone_test.jpg — "
        "check that the cone is orange and adjust HSV_LOWER/HSV_UPPER if needed"
    )
```

---

### Step 6 — Run All Tests

```bash
uv run pytest tests/ -v
```

**What you should see:**

```
tests/test_sim_driver.py::test_set_motor_speeds_stores_values       PASSED ✅
tests/test_sim_driver.py::test_read_imu_returns_correct_structure   PASSED ✅
tests/test_sim_driver.py::test_get_camera_frame_correct_shape       PASSED ✅
tests/test_sim_driver.py::test_shutdown_zeros_all_motors            PASSED ✅
tests/test_safety_layer.py::test_send_speeds_accepted_within_limits PASSED ✅
tests/test_safety_layer.py::test_send_speeds_clamped_to_max         PASSED ✅
tests/test_safety_layer.py::test_jarvis_mode_uses_lower_speed_cap   PASSED ✅
tests/test_safety_layer.py::test_emergency_stop_zeroes_and_latches  PASSED ✅
tests/test_safety_layer.py::test_reset_clears_latch                 PASSED ✅
tests/test_mode_machine.py::test_starts_in_safe_park               PASSED ✅
tests/test_mode_machine.py::test_switch_from_safe_park_to_normal    PASSED ✅
tests/test_mode_machine.py::test_cannot_jump_between_active_modes   PASSED ✅
tests/test_perception.py::test_black_frame_returns_default_result   PASSED ✅
tests/test_perception.py::test_colour_filter_detects_orange_pixels  PASSED ✅
tests/test_perception.py::test_steering_error_is_zero_when_centred  PASSED ✅
tests/test_perception.py::test_steering_error_is_negative_when_left PASSED ✅
tests/test_perception.py::test_real_cone_image_detects_one_cone     PASSED ✅  (or SKIPPED)

17 passed in 0.XXs
```

> If `test_real_cone_image` is `SKIPPED` — that's fine. Add the photo and re-run to get it to `PASSED`.

---

### Step 7 — Tune the HSV Thresholds (if needed)

If `test_real_cone_image` fails even with a photo, your orange colour may fall outside the default `HSV_LOWER / HSV_UPPER` range. Find the right values with this helper:

```bash
uv run python -c "
import cv2, numpy

img = cv2.imread('tests/data/cone_test.jpg')
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

# Click on an orange pixel to get its HSV value
# (or just print the min/max over the whole image for now)
print('HSV min:', hsv.min(axis=(0,1)))
print('HSV max:', hsv.max(axis=(0,1)))
print('HSV mean:', hsv.mean(axis=(0,1)).astype(int))
"
```

Adjust `HSV_LOWER` and `HSV_UPPER` in `perception.py` until the test passes.

---

### Step 8 — Commit

```bash
git add .
git commit -m "Phase 4: Perception module with cone detection and 17 passing tests"
```

---

## 📁 New Files in Phase 4

| File | Purpose |
|------|---------|
| `src/perception/result.py` | `ConeDetection` and `PerceptionResult` dataclasses |
| `src/perception/perception.py` | `Perception` class — colour filter, contour detection, gap estimation |
| `tests/data/cone_test.jpg` | A real cone photo for the integration test |
| `tests/test_perception.py` | 5 perception tests (4 always run + 1 needs the photo) |

---

## ⚠️ Common Mistakes

| Mistake | Fix |
|---------|-----|
| `cv2.COLOR_RGB2HSV` on a camera frame | OpenCV always loads as BGR — use `COLOR_BGR2HSV` |
| `HSV_LOWER` hue = 10 but cone doesn't detect | Orange can straddle hue 0 and 180 (red-orange). Try hue 0–15 and also 165–180 with two separate masks combined with `cv2.bitwise_or` |
| `findContours` returns nothing | Check that the mask has white pixels at all — print `mask.max()` |
| Aspect ratio filter removes real cones | Increase `MAX_ASPECT_RATIO` to 5.0 or 6.0 — cones in photos can appear thin |
| `MIN_CONE_AREA` too high | A distant cone is small — start with 100 and raise it once you have more test images |
| `steering_error` has wrong sign | Re-read the formula: `gap_centre_x - IMAGE_CENTRE_X`. Left of centre → negative → steer left ✅ |

---

## ✅ Phase 4 Success Checklist

- [ ] 🟢 `uv run pytest tests/ -v` → **17 passed** (or 16 passed + 1 skipped if no photo yet)
- [ ] 🟢 Black frame test: `cones_detected = False`, `gap_centre_x = 320`
- [ ] 🟢 Orange rectangle test: `mask.max() == 255`
- [ ] 🟢 Real cone photo test: **at least 1 cone detected** (not skipped)
- [ ] 🟢 Git commit done

---

## 🎊 What You Have After Phase 4

The robot can see. 👁️

- 🟠 Orange cones are detected using HSV colour thresholds — robust to lighting
- 📐 The gap between cones is estimated in pixels
- ↔️ A `steering_error` tells the planner exactly how much to correct
- 🧪 Tested on both synthetic frames and a real photo
- 🏗️ Clean separation: `Perception` only knows about frames, never about motors

---

## 🎉 When Done

Tell me **"Phase 4 done!"** and we move to **Phase 5 — Planner & Controller** 🧭

In Phase 5 you will:
- Write the `Planner` that reads `PerceptionResult` and decides heading + speed
- Write the `Controller` that converts heading + speed into three wheel speeds using the omni-wheel kinematics
- Handle ramp climbing, see-saw, carton smashing, and pendulum timing as planner states

The robot will drive itself — in simulation — for the first time. 🏁

---

*Phase 4 — Perception: Cone Detection*

