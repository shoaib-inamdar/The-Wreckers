import cv2
import numpy
from src.hal.interface import HardwareInterface
from src.perception.result import ConeDetection, PerceptionResult

# ── Tuning constants (adjust once real cone photos are tested) ───────────────
# HSV hue range for orange cones.
# Hue in OpenCV is 0–180 (not 0–360). Orange is roughly hue 5–25.
HSV_LOWER = numpy.array([5,  120,  80])   # [hue_min, sat_min, val_min]
HSV_UPPER = numpy.array([25, 255, 255])   # [hue_max, sat_max, val_max]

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
        """
        frame = self.hal.get_camera_frame()
        if frame is None:
            return PerceptionResult()

        mask = self._colour_filter(frame)
        cones = self._detect_cones(mask)
        gap_centre_x, gap_width = self._estimate_gap(cones)

        return PerceptionResult(
            cones=cones,
            gap_centre_x=gap_centre_x,
            gap_width=gap_width,
            raw_mask=mask,
        )

    def _colour_filter(self, frame: numpy.ndarray) -> numpy.ndarray:
        """
        Convert to HSV and threshold for orange pixels.
        Returns a binary mask: 255 = orange pixel, 0 = everything else.
        """
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, HSV_LOWER, HSV_UPPER)

        kernel = numpy.ones((5, 5), numpy.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  kernel)  # remove small specks
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  # fill small holes

        return mask

    def _detect_cones(self, mask: numpy.ndarray) -> list[ConeDetection]:
        """
        Find contours in the mask and filter to cone-shaped blobs.
        Returns a list of ConeDetection objects.
        """
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        cones = []
        for contour in contours:                     # FIX 1: was "for each contour:"
            area = cv2.contourArea(contour)
            if area < MIN_CONE_AREA:
                continue

            x, y, w, h = cv2.boundingRect(contour)
            aspect = h / w
            if aspect > MAX_ASPECT_RATIO:
                continue

            cx = x + w // 2
            cy = y + h // 2
            side = "left" if cx < IMAGE_CENTRE_X else "right"

            cones.append(ConeDetection(cx=cx, cy=cy, area=area, side=side))

        return cones

    def _estimate_gap(self, cones: list[ConeDetection]) -> tuple[int, int]:
        """
        Find the gap between the leftmost and rightmost cone.
        Returns (gap_centre_x, gap_width).
        """
        if not cones:                                 # FIX 2: was "if cones is None"
            return (IMAGE_CENTRE_X, 0)               # (a list is never None — it's empty)

        left_cones  = [c for c in cones if c.side == "left"]
        right_cones = [c for c in cones if c.side == "right"]

        # FIX 3: was truncated / incomplete — added full logic below
        if not left_cones and not right_cones:
            return (IMAGE_CENTRE_X, 0)

        if left_cones and not right_cones:
            # Only left cones visible — aim right of the leftmost
            best_left = max(left_cones, key=lambda c: c.cx)
            return (min(best_left.cx + 150, IMAGE_WIDTH - 1), 0)

        if right_cones and not left_cones:
            # Only right cones visible — aim left of the rightmost
            best_right = min(right_cones, key=lambda c: c.cx)
            return (max(best_right.cx - 150, 0), 0)

        # Both sides present — find the innermost cone on each side
        left_bound  = max(c.cx for c in left_cones)   # rightmost of left cones
        right_bound = min(c.cx for c in right_cones)  # leftmost of right cones

        gap_centre_x = (left_bound + right_bound) // 2
        gap_width    = max(0, right_bound - left_bound)

        return (gap_centre_x, gap_width)
