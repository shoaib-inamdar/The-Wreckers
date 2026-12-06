"""
calibrate_cone_distance.py — Focal-length calibration for cone distance estimation.

Steps:
  1. Place a cone at exactly KNOWN_DISTANCE_M metres from the camera.
  2. Run this script: uv run python tests/calibrate_cone_distance.py
  3. The script opens a live window. When it detects the cone, press SPACE to capture.
  4. It measures the apparent height of the nearest cone in pixels and computes:
       focal_length = (apparent_height_px × KNOWN_DISTANCE_M) / CONE_REAL_HEIGHT_M
  5. The result is saved to tests/cone_focal_length.txt.
     test_cone_detection_live.py reads this file automatically.

Usage:
  uv run python tests/calibrate_cone_distance.py
  uv run python tests/calibrate_cone_distance.py --cam 1 --distance 1.5

Formula reminder:
  distance = (real_height × focal_length) / apparent_height_px
"""

import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.perception.perception import Perception

CALIB_FILE = Path(__file__).parent / "cone_focal_length.txt"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cam",      type=int,   default=0,    help="Camera index")
    parser.add_argument("--distance", type=float, default=1.0,
                        help="Known distance from camera to cone centre (metres)")
    parser.add_argument("--height",   type=float, default=0.30,
                        help="Real cone height in metres (default: 0.30 m)")
    parser.add_argument("--w",        type=int,   default=640)
    parser.add_argument("--h",        type=int,   default=480)
    args = parser.parse_args()

    cap = cv2.VideoCapture(args.cam)
    if not cap.isOpened():
        print(f"[ERROR] Cannot open camera {args.cam}")
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  args.w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.h)

    perception = Perception()
    best_cone  = None

    print("=" * 60)
    print(" Cone Distance Calibration")
    print(f"   Known distance : {args.distance} m")
    print(f"   Cone height    : {args.height} m")
    print("=" * 60)
    print(" Place the cone at the known distance and press SPACE to capture.")
    print(" Press Q to quit without saving.\n")

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        result = perception.process(frame)
        display = frame.copy()

        for cone in result.cones:
            color_bgr = (0, 0, 220) if cone.color == "red" else (0, 200, 220)
            cv2.circle(display, (cone.x, cone.y), cone.radius, color_bgr, 2)
            cv2.putText(display,
                        f"{cone.color} r={cone.radius}px",
                        (cone.x - cone.radius, cone.y - cone.radius - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color_bgr, 1)

        instruction = "SPACE = capture | Q = quit"
        cv2.putText(display, instruction,
                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 220, 220), 1)

        # Highlight the best (nearest = largest) cone
        all_cones = sorted(result.cones, key=lambda c: c.radius, reverse=True)
        if all_cones:
            best = all_cones[0]
            cv2.circle(display, (best.x, best.y), best.radius + 4, (0, 255, 0), 2)
            cv2.putText(display, f"Best cone radius: {best.radius}px",
                        (10, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (100, 255, 100), 1)
            best_cone = best

        cv2.imshow("Calibration", display)
        key = cv2.waitKey(1) & 0xFF

        if key in (ord('q'), 27):
            print("[CAL] Cancelled — no file saved.")
            break

        elif key == ord(' '):
            if best_cone is None:
                print("[CAL] No cone detected! Try again.")
                continue

            # apparent height ≈ 2 × radius (assume circle encloses cone)
            apparent_height_px = best_cone.radius * 2
            focal_length = (apparent_height_px * args.distance) / args.height

            print(f"\n[CAL] Captured cone: radius={best_cone.radius}px "
                  f"apparent_height={apparent_height_px}px")
            print(f"[CAL] Computed focal length: {focal_length:.2f} px")

            CALIB_FILE.write_text(f"{focal_length:.4f}")
            print(f"[CAL] Saved to: {CALIB_FILE}")
            print("[CAL] Done! Now run:  uv run python tests/test_cone_detection_live.py")
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

