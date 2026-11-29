
"""
Ramp sector navigator (15–35 m, 11–51 s).

Reduced speed for the incline.  If the IMU pitch exceeds 15 degrees,
speed drops further to 0.3 to prevent the robot from charging the ramp.
Lateral cone-following is unchanged.
"""

from __future__ import annotations

from src.planner.planner import Planner


class SectorRamp:
    """Navigate the inclined ramp sector."""

    SPEED_NORMAL: float = 0.5
    SPEED_STEEP: float = 0.3
    PITCH_THRESHOLD_DEG: float = 15.0

    def __init__(self, controller=None) -> None:
        """
        Initialize ramp navigator.

        Args:
            controller: Optional injected Controller reference.
        """
        self._controller = controller
        self._planner = Planner(base_speed=self.SPEED_NORMAL)

    def process(self, frame: dict) -> dict:
        """
        Process frame and generate ramp navigation commands.

        Args:
            frame: Dictionary containing perception and IMU data.

        Returns:
            {
                "sector": "ramp",
                "vy": float,
                "steer": float
            }
        """
        perception = frame.get(
            "perception",
            {
                "cones": [],
                "gap_center_x": 0.0
            }
        )
        imu = frame.get("imu", {})
        pitch_deg = float(imu.get("pitch_deg", 0.0))

        _, steer = self._planner.plan(perception)
        if abs(pitch_deg) > self.PITCH_THRESHOLD_DEG:
            vy = self.SPEED_STEEP
        else:
            vy = self.SPEED_NORMAL

        return {
            "sector": "ramp",
            "vy": vy,
            "steer": steer
        }
