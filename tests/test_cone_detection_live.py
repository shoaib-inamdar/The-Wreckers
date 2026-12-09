
# tests/test_cone_detection_live.py
"""
Live cone detection test with webcam.

Controls:
    C = toggle HSV calibration trackbars
    S = save current frame as PNG
    Q = quit

Run:
    uv run python tests/test_cone_detection_live.py
    uv run python tests/test_cone_detection_live.py --cam 1  # second camera
"""

import argparse
import sys
import time

import cv2
import numpy as np


# Default HSV ranges
RED_LOWER_1 = np.array([0, 120, 70])
RED_UPPER_1 = np.array([10, 255, 255])

RED_LOWER_2 = np.array([170, 120, 70])
RED_UPPER_2 = np.array([180, 255, 255])

YELLOW_LOWER = np.array([20, 100, 100])
YELLOW_UPPER = np.array([35, 255, 255])


CONE_REAL_HEIGHT_MM = 750   # standard Indian traffic cone
FOCAL_LENGTH_PX = 600       # calibrate with calibrate_cone_distance.py


def detect_cones(frame: np.ndarray) -> list[dict]:
    """Detect red and yellow cones in a BGR frame."""

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    h, w = frame.shape[:2]

    cones = []

    # Red mask (two ranges combined)
    mask_r1 = cv2.inRange(hsv, RED_LOWER_1, RED_UPPER_1)
    mask_r2 = cv2.inRange(hsv, RED_LOWER_2, RED_UPPER_2)
    mask_red = cv2.bitwise_or(mask_r1, mask_r2)

    # Yellow mask
    mask_yellow = cv2.inRange(hsv, YELLOW_LOWER, YELLOW_UPPER)

    for color, mask in [("red", mask_red), ("yellow", mask_yellow)]:

        # Morphological cleanup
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

        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_CLOSE,
            kernel,
            iterations=2
        )

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        for cnt in contours:

            area = cv2.contourArea(cnt)

            if area < 500:   # ignore tiny blobs
                continue

            x, y, cw, ch = cv2.boundingRect(cnt)

            # Cone should be taller than wide
            if ch < cw * 0.8:
                continue

            cx_norm = (x + cw / 2) / w * 2 - 1
            cy_norm = (y + ch / 2) / h * 2 - 1

            # Normalize -1 to +1
            dist_m = (
                (CONE_REAL_HEIGHT_MM * FOCAL_LENGTH_PX) / (ch * 1000)
                if ch > 0 else 0.0
            )

            cones.append({
                "color": color,
                "cx": cx_norm,
                "cy": cy_norm,
                "area": area,
                "bbox": (x, y, cw, ch),
                "dist_m": round(dist_m, 2),
            })

            print(
                f"[CONE] {color.upper():6s}  "
                f"cx={cx_norm:+.2f}  "
                f"dist={dist_m:.2f}m  "
                f"area={int(area)}"
            )

    return cones


def draw_cones(frame: np.ndarray, cones: list[dict]) -> np.ndarray:

    out = frame.copy()

    for c in cones:

        x, y, cw, ch = c["bbox"]

        color_bgr = (
            (0, 0, 220)
            if c["color"] == "red"
            else (0, 215, 255)
        )

        cv2.rectangle(
            out,
            (x, y),
            (x + cw, y + ch),
            color_bgr,
            2
        )

        label = f"{c['color']} {c['dist_m']:.1f}m"

        cv2.putText(
            out,
            label,
            (x, y - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color_bgr,
            2
        )

    # Center line
    h, w = out.shape[:2]

    cv2.line(
        out,
        (w // 2, 0),
        (w // 2, h),
        (100, 100, 100),
        1
    )

    # Gap center
    red_cones = [c for c in cones if c["color"] == "red"]
    yellow_cones = [c for c in cones if c["color"] == "yellow"]

    if red_cones and yellow_cones:

        gap_cx = (
            red_cones[0]["cx"] + yellow_cones[0]["cx"]
        ) / 2

        gap_x = int((gap_cx + 1) / 2 * w)

        cv2.circle(
            out,
            (gap_x, h // 2),
            10,
            (0, 255, 0),
            -1
        )

        cv2.putText(
            out,
            f"GAP: {gap_cx:+.2f}",
            (gap_x - 40, h // 2 - 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 0),
            2
        )

    return out


def main(cam_id: int) -> None:

    cap = cv2.VideoCapture(cam_id)

    if not cap.isOpened():
        print(f"[ERROR] Cannot open camera {cam_id}")
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    print(
        "Cone detection running. "
        "Controls: C=calibrate  S=save  Q=quit"
    )

    frame_count = 0

    while True:

        ret, frame = cap.read()

        if not ret:
            print("[WARN] Frame drop")
            continue

        cones = detect_cones(frame)
        display = draw_cones(frame, cones)

        # FPS counter
        frame_count += 1

        cv2.putText(
            display,
            f"Cones: {len(cones)}",
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (200, 200, 200),
            2
        )

        cv2.imshow("Cone Detection", display)

        key = cv2.waitKey(1) & 0xFF

        if key == ord("q"):
            break

        elif key == ord("s"):
            fname = f"cone_frame_{int(time.time())}.png"
            cv2.imwrite(fname, frame)
            print(f"[SAVED] {fname}")

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--cam",
        type=int,
        default=0,
        help="Camera index"
    )

    args = parser.parse_args()

    main(args.cam)

