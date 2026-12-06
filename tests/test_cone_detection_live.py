"""
test_cone_detection_live.py — Live cone detection test using the webcam/Pi camera.

This is a manual visual test, NOT a pytest test.
Run it standalone:  uv run python tests/test_cone_detection_live.py

Keyboard shortcuts during the live window:
  Q / Esc  — quit
  S        — save a snapshot to tests/snapshots/
  C        — toggle HSV calibration overlay (shows the masks)
  D        — toggle distance estimation overlay

What it does:
  1. Opens the camera (or a video file if --video is given).
  2. Runs Perception.process() on every frame.
  3. Draws detected cone bounding circles and annotations.
  4. Prints cone distances if focal length is calibrated
     (run calibrate_cone_distance.py first).

Usage:
  uv run python tests/test_cone_detection_live.py
  uv run python tests/test_cone_detection_live.py --cam 1
  uv run python tests/test_cone_detection_live.py --video my_track.mp4
"""

import argparse
import sys
import os
import time
from pathlib import Path

import cv2
import numpy as np

# Allow importing from project root
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src.perception.perception import Perception

# ── Focal length (set by calibrate_cone_distance.py) ─────────────────────────
# If not yet calibrated, distance will show "?" in the overlay.
FOCAL_LENGTH_PX: float | None = None   # Will be loaded from calibration file
CONE_REAL_HEIGHT_M = 0.30              # Real cone height in metres (adjust to your cones)

CALIB_FILE = Path(__file__).parent / "cone_focal_length.txt"


def _load_calibration() -> None:
    global FOCAL_LENGTH_PX
    if CALIB_FILE.exists():
        try:
            FOCAL_LENGTH_PX = float(CALIB_FILE.read_text().strip())
            print(f"[CAL] Loaded focal length: {FOCAL_LENGTH_PX:.1f} px")
        except ValueError:
            print("[CAL] Warning: could not parse calibration file. Distance disabled.")
    else:
        print("[CAL] No calibration file found. Run calibrate_cone_distance.py first.")


def _estimate_distance(cone_height_px: float) -> str:
    if FOCAL_LENGTH_PX is None or cone_height_px <= 0:
        return "?m"
    dist = (CONE_REAL_HEIGHT_M * FOCAL_LENGTH_PX) / cone_height_px
    return f"{dist:.2f}m"


def _draw_annotations(
    frame: np.ndarray,
    result,
    show_distance: bool = True,
) -> np.ndarray:
    """Draw circles and labels on detected cones."""
    out = frame.copy()

    color_map = {"red": (0, 0, 220), "yellow": (0, 200, 220)}

    for cone in result.cones:
        bgr = color_map.get(cone.color, (200, 200, 200))
        # Circle around cone
        cv2.circle(out, (cone.x, cone.y), cone.radius, bgr, 2)
        cv2.circle(out, (cone.x, cone.y), 3, bgr, -1)

        # Label
        dist_str = ""
        if show_distance:
            # Use radius * 2 as rough proxy for cone height in pixels
            dist_str = " " + _estimate_distance(cone.radius * 2)
        label = f"{cone.color.upper()} ({cone.side}){dist_str}"
        cv2.putText(out, label,
                    (cone.x - cone.radius, cone.y - cone.radius - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, bgr, 1, cv2.LINE_AA)

    # Gap info
    if hasattr(result, "gap_centre"):
        cx = int(frame.shape[1] / 2 + result.gap_centre)
        cv2.line(out, (cx, 0), (cx, frame.shape[0]), (0, 255, 100), 1)

    # Corner stats
    n_red    = sum(1 for c in result.cones if c.color == "red")
    n_yellow = sum(1 for c in result.cones if c.color == "yellow")
    cv2.putText(out,
                f"Red: {n_red}  Yellow: {n_yellow}  "
                f"Gap: {getattr(result, 'gap_width_px', 0):.0f}px",
                (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                (220, 220, 220), 1, cv2.LINE_AA)

    return out


def _draw_hsv_masks(frame: np.ndarray) -> np.ndarray:
    """Return a side-by-side view: original | red mask | yellow mask."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    red1 = cv2.inRange(hsv, np.array([0,  120, 70]),  np.array([10,  255, 255]))
    red2 = cv2.inRange(hsv, np.array([170, 120, 70]), np.array([180, 255, 255]))
    red_mask = cv2.bitwise_or(red1, red2)

    yellow_mask = cv2.inRange(
        hsv, np.array([20, 100, 100]), np.array([35, 255, 255])
    )

    h, w = frame.shape[:2]
    red_bgr    = cv2.cvtColor(red_mask,    cv2.COLOR_GRAY2BGR)
    yellow_bgr = cv2.cvtColor(yellow_mask, cv2.COLOR_GRAY2BGR)

    # Colour-tint each mask panel
    red_panel    = red_bgr.copy();    red_panel[:, :, 0] = 0;  red_panel[:, :, 1] = 0
    yellow_panel = yellow_bgr.copy(); yellow_panel[:, :, 2] = 0

    side_by_side = np.concatenate([
        cv2.resize(frame,        (w // 2, h // 2)),
        cv2.resize(red_panel,    (w // 2, h // 2)),
        cv2.resize(yellow_panel, (w // 2, h // 2)),
    ], axis=1)

    return side_by_side


# ── Snapshot helper ───────────────────────────────────────────────────────────

def _save_snapshot(frame: np.ndarray) -> str:
    snap_dir = Path(__file__).parent / "snapshots"
    snap_dir.mkdir(exist_ok=True)
    fname = snap_dir / f"cone_{int(time.time())}.jpg"
    cv2.imwrite(str(fname), frame)
    return str(fname)


# ── Main ──────────────────────────────────────────────────────────────────────

def main():
    _load_calibration()

    parser = argparse.ArgumentParser()
    parser.add_argument("--cam",   type=int,  default=0,  help="Camera index (default 0)")
    parser.add_argument("--video", type=str,  default="", help="Path to video file (overrides --cam)")
    parser.add_argument("--w",     type=int,  default=640, help="Capture width")
    parser.add_argument("--h",     type=int,  default=480, help="Capture height")
    args = parser.parse_args()

    src = args.video if args.video else args.cam
    cap = cv2.VideoCapture(src)

    if not cap.isOpened():
        print(f"[ERROR] Cannot open camera/video: {src}")
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  args.w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.h)

    perception    = Perception()
    show_masks    = False
    show_distance = True

    print("[LIVE] Press  Q/Esc = quit | S = snapshot | C = toggle masks | D = toggle distance")

    fps_time = time.monotonic()
    fps_count = 0
    fps_val   = 0.0

    while True:
        ok, frame = cap.read()
        if not ok:
            print("[LIVE] End of stream.")
            break

        # FPS calc
        fps_count += 1
        now = time.monotonic()
        if now - fps_time >= 1.0:
            fps_val   = fps_count / (now - fps_time)
            fps_count = 0
            fps_time  = now

        result = perception.process(frame)

        if show_masks:
            display = _draw_hsv_masks(frame)
        else:
            display = _draw_annotations(frame, result, show_distance)

        cv2.putText(display, f"{fps_val:.1f} fps",
                    (display.shape[1] - 90, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (180, 180, 180), 1)

        cv2.imshow("Cone Detection Live Test", display)
        key = cv2.waitKey(1) & 0xFF

        if key in (ord('q'), 27):   # Q or Esc
            break
        elif key == ord('s'):
            path = _save_snapshot(display)
            print(f"[SNAP] Saved: {path}")
        elif key == ord('c'):
            show_masks = not show_masks
            print(f"[MODE] Mask overlay: {'ON' if show_masks else 'OFF'}")
        elif key == ord('d'):
            show_distance = not show_distance
            print(f"[MODE] Distance overlay: {'ON' if show_distance else 'OFF'}")

    cap.release()
    cv2.destroyAllWindows()
    print("[LIVE] Done.")


if __name__ == "__main__":
    main()

