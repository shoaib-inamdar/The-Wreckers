
"""
Runway sector navigator (0–15 m, 0–11 s).

Straightforward cone-following at cruise speed.
Cones are well-spaced; standard Planner output is sufficient.
"""
from __future__ import annotations

from src.planner.planner import Planner


class SectorRunway:
    """Navigate the runway sector at cruise speed."""

    SPEED: float = 0.7

    def __init__(self, controller=None) -> None:
        """
        Initialize runway navigator.

        Args:
            controller: Optional injected Controller reference.
        """
        self._controller = controller
        self._planner = Planner(base_speed=self.SPEED)

    def process(self, frame: dict) -> dict:
        """
        Process camera frame and generate navigation commands.

        Args:
            frame: Dictionary containing perception data.

        Returns:
            {
                "sector": "runway",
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

       
        vy, steer = self._planner.plan(perception)
        vy = self.SPEED

        return {
            "sector": "runway",
            "vy": vy,
            "steer": steer
        }
