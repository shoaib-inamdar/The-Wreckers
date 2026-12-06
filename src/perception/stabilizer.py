"""
Camera image stabilizer using IMU pitch feedback.

The Wrecking Ball's cameras are mounted on a boom arch that tilts with
the pendulum inside the shell. At cruise the pendulum swings ~5°; at
stall it can reach up to 46°. This module corrects the captured frame
so cone detection always receives a level image.

Usage:
    stabilizer = CameraStabilizer()
    corrected = stabilizer.stabilize(frame, pitch_deg=imu_data['pitch'])
"""

import cv2
import numpy as np


class CameraStabilizer:
    """
    Applies an affine rotation to a camera frame to correct for IMU pitch.

    Args:
        rotation_scale: Empirical scale between IMU pitch and camera tilt.
            Default 0.8 — tune at venue by comparing against known-horizontal target.
    """

    def __init__(self, rotation_scale: float = 0.8):
        self.rotation_scale = rotation_scale

    def stabilize(self, frame: np.ndarray, pitch_deg: float) -> np.ndarray:
        """
        Correct camera tilt caused by pendulum swing.

        Args:
            frame:     Raw BGR frame from cv2 (H x W x 3, uint8).
            pitch_deg: IMU pitch in degrees. Positive = nose-down.

        Returns:
            Corrected BGR frame of the same shape.
        """
        if frame is None or frame.size == 0:
            return frame

        h, w    = frame.shape[:2]
        center  = (w // 2, h // 2)
        angle   = -pitch_deg * self.rotation_scale   # negative = correct forward tilt

        M         = cv2.getRotationMatrix2D(center, angle, 1.0)
        corrected = cv2.warpAffine(
            frame, M, (w, h),
            flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_REPLICATE,
        )
        return corrected

    def set_scale(self, scale: float) -> None:
        """Adjust at venue without restarting: stabilizer.set_scale(0.65)"""
        self.rotation_scale = scale
        print(f"[Stabilizer] rotation_scale updated to {scale}")

