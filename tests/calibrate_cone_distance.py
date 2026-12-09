
# tests/calibrate_cone_distance.py
"""
Calibrate the focal length for cone distance estimation.

1. Place a cone exactly 1.0 m from the camera.
2. Run this script.
3. Press C to capture → focal length is calculated and saved.

Run:
    uv run python tests/calibrate_cone_distance.py
"""

import json
import os
import sys

import cv2
import numpy as np
from typing import Optional

KNOWN_DISTANCE_M = 1.0
CONE_HEIGHT_MM = 750

RED_LOWER_1 = np.array([0, 120, 70])
RED_UPPER_1 = np.array([10, 255, 255])

RED_LOWER_2 = np.array([170, 120, 70])
RED_UPPER_2 = np.array([180, 255, 255])


def find_largest_red_cone(frame: np.ndarray) -> Optional[int]:
    """Return pixel height of the largest red cone in frame, or None."""

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    m1 = cv2.inRange(hsv, RED_LOWER_1, RED_UPPER_1)
    m2 = cv2.inRange(hsv, RED_LOWER_2, RED_UPPER_2)

    mask = cv2.bitwise_or(m1, m2)

    kernel = cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE,
        (7, 7)
    )

    mask = cv2.morphologyEx(
        mask,
        cv2.MORPH_OPEN,
        kernel,
        iterations=2
    )

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    if not contours:
        return None

    largest = max(contours, key=cv2.contourArea)

    _, _, _, ch = cv2.boundingRect(largest)

    return ch


def main() -> None:

    cap = cv2.VideoCapture(0)

    if not cap.isOpened():
        print("[ERROR] Cannot open camera")
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    print(
        f"Place a RED cone exactly "
        f"{KNOWN_DISTANCE_M:.1f}m from the camera."
    )

    print("Press C to calibrate, Q to quit.")

    while True:

        ret, frame = cap.read()

        if not ret:
            continue

        ch = find_largest_red_cone(frame)

        label = (
            f"Cone height: {ch}px"
            if ch
            else "No red cone found"
        )

        cv2.putText(
            frame,
            label,
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 200, 0),
            2
        )

        cv2.putText(
            frame,
            "C=calibrate  Q=quit",
            (10, 460),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (200, 200, 200),
            1
        )

        cv2.imshow("Calibration", frame)

        key = cv2.waitKey(1) & 0xFF

        if key == ord("q"):
            break

        elif key == ord("c"):

            if ch and ch > 0:

                focal = (
                    ch * KNOWN_DISTANCE_M * 1000
                ) / CONE_HEIGHT_MM

                print(
                    f"\n✅ Calibrated! "
                    f"Cone height={ch}px → "
                    f"FOCAL_LENGTH_PX = {focal:.1f}"
                )

                os.makedirs("config", exist_ok=True)

                with open(
                    "config/cone_calibration.json",
                    "w"
                ) as f:

                    json.dump(
                        {
                            "focal_length_px": focal,
                            "cone_height_mm": CONE_HEIGHT_MM,
                            "calibrated_at_m": KNOWN_DISTANCE_M
                        },
                        f,
                        indent=2
                    )

                print("Saved to config/cone_calibration.json")

            else:
                print(
                    "[WARN] No red cone detected — "
                    "point camera at a red cone!"
                )

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
