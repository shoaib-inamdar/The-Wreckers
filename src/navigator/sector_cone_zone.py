
"""
Cone Zone sector navigator (35–55 m, 51–95 s).

The cones are tighter and the minimum turn radius is ~2.5 m at this speed.
Two key adaptations:
  1. Speed reduced to 0.45 to give more time for ballast to respond.
  2. Steer is amplified ×1.5 (clamped) so the planner's small errors
     produce larger ballast corrections — essential for tight gaps.
  3. Anticipation: if the gap is offset by > 0.3, we start steering
     immediately (don't wait for a cone to reach the edge of frame).
"""

from __future__ import annotations
from src.planner.planner import Planner


STEER_AMP: float = 1.5
ANTICIPATION_THRESH: float = 0.3


class SectorConeZone:
    """Navigate the tight cone zone sector with amplified steering."""

    SPEED: float = 0.45

    def __init__(self, controller=None) -> None:
        """
        Initialize cone zone navigator.

        Args:
            controller: Optional injected Controller reference.
        """
        self._controller = controller
        self._planner = Planner(base_speed=self.SPEED)

    def process(self, frame: dict) -> dict:
        """
        Parameters
        ----------
        frame : dict
            Must contain 'perception' key.

        Returns
        -------
        dict  {"sector": "cone_zone", "vy": float, "steer": float}
        """
        perception = frame.get(
            "perception",
            {
                "cones": [],
                "gap_center_x": 0.0
            }
        )

        gap_cx = float(perception.get("gap_center_x", 0.0))
        _, steer = self._planner.plan(perception)

        steer *= STEER_AMP

      
        if abs(gap_cx) > ANTICIPATION_THRESH:
            early_correction = gap_cx * STEER_AMP

            if abs(early_correction) > abs(steer):
                steer = early_correction

        
        steer = max(-1.0, min(1.0, steer))

        return {
            "sector": "cone_zone",
            "vy": self.SPEED,
            "steer": steer
        }
