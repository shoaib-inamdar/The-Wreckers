import cv2
import numpy as np
import logging
from src.perception.result import ConeDetection, PerceptionResult
from src.perception.stabilizer import CameraStabilizer

log=logging.getLogger(__name__)

# Red wraps around 0° in HSV — needs TWO ranges
HSV_RED_LOWER_1  = np.array([0,   120, 70],  dtype=np.uint8)
HSV_RED_UPPER_1  = np.array([10,  255, 255], dtype=np.uint8)
HSV_RED_LOWER_2  = np.array([170, 120, 70],  dtype=np.uint8)
HSV_RED_UPPER_2  = np.array([180, 255, 255], dtype=np.uint8)

# Yellow is a single range around 25–35°
HSV_YELLOW_LOWER = np.array([20,  100, 100], dtype=np.uint8)
HSV_YELLOW_UPPER = np.array([35,  255, 255], dtype=np.uint8)

MIN_CONTOUR_AREA    = 300    # pixels² — smaller blobs are noise
MAX_CONES=5  # max cones to report per colour per frame

class Perception:
    """
    Detects RED and YELLOW traffic cones in a camera frame.
    RED cones are the RIGHT boundary.
    YELLOW cones are the LEFT boundary.
    """

    def __init__(self):
        self._stabilizer = CameraStabilizer(rotation_scale=0.8)
        log.info("[PERCEPTION] Ready — RED=right, YELLOW=left")


    def process(self, frame: np.ndarray, imu: dict | None = None) -> PerceptionResult:   # BUG FIX: was missing "frame" parameter!
        """
        Detect cones in a BGR image, with optional IMU-driven stabilization.

        Args:
            frame: numpy array (H, W, 3) BGR uint8
            imu:   optional IMU dict with key "pitch" (degrees).
                   When provided the frame is rotated to compensate for pendulum tilt
                   before cone detection, giving more reliable results on the ramp.

        Returns:
            PerceptionResult with all detected cones and gap metrics.
        """
        if frame is None or frame.size == 0:
            return PerceptionResult(cones=[], image_width=640)

        # ── Stabilize if IMU data available ──────────────────────────────────
        if imu is not None:
            frame = self._stabilizer.stabilize(frame, pitch_deg=imu.get("pitch", 0.0))

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        h, w = frame.shape[:2]

        red_mask    = self._red_mask(hsv)
        yellow_mask = cv2.inRange(hsv, HSV_YELLOW_LOWER, HSV_YELLOW_UPPER)

        red_cones    = self._extract_cones(red_mask,    "right", "red",    w, h)
        yellow_cones = self._extract_cones(yellow_mask, "left",  "yellow", w, h)

        all_cones = red_cones + yellow_cones
        return PerceptionResult(cones=all_cones, image_width=w)

    def _red_mask(self, hsv: np.ndarray) -> np.ndarray:
        """Red wraps around 0° in HSV — combine two ranges."""
        m1 = cv2.inRange(hsv, HSV_RED_LOWER_1, HSV_RED_UPPER_1)
        m2 = cv2.inRange(hsv, HSV_RED_LOWER_2, HSV_RED_UPPER_2)
        return cv2.bitwise_or(m1, m2)

    def _extract_cones(
        self,
        mask: np.ndarray,
        side: str,
        color: str,
        img_w: int,
        img_h: int,
    ) -> list[ConeDetection]:
        """Find contours in the mask and return ConeDetection objects."""
        # Morphological clean-up: remove noise, fill small holes
        kernel  = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        cleaned = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  kernel)
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        cones = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < MIN_CONTOUR_AREA:
                continue

            (cx, cy), radius = cv2.minEnclosingCircle(contour)
            cones.append(ConeDetection(
                side=side,
                x=int(cx),
                y=int(cy),
                radius=int(radius),
                color=color,
            ))

        # Sort by radius descending (largest = closest)
        cones.sort(key=lambda c: c.radius, reverse=True)
        return cones[:MAX_CONES]

    def _estimate_gap(self, red_cones: list, yellow_cones: list, img_w: int) -> tuple[float, float]:
        """
        Estimate the gap centre and width between the nearest red and yellow cone.

        Returns:
            (steering_error, gap_width_px)
            steering_error: pixels from image centre to gap centre
                            positive = gap is to the right
            gap_width_px:   width of the gap in pixels
        """
        centre = img_w / 2.0

        if red_cones and yellow_cones:
            # Nearest cone of each colour (largest radius = closest)
            right_x = red_cones[0].x
            left_x  = yellow_cones[0].x
            gap_centre  = (right_x + left_x) / 2.0
            gap_width   = abs(right_x - left_x)
            return gap_centre - centre, gap_width

        if red_cones:
            # Only right boundary visible — steer left toward it
            gap_centre = red_cones[0].x - 100
            return gap_centre - centre, 150.0

        if yellow_cones:
            # Only left boundary visible — steer right away from it
            gap_centre = yellow_cones[0].x + 100
            return gap_centre - centre, 150.0

        # No cones at all — drive straight
        return 0.0, 999.0