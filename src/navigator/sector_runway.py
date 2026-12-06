"""Runway sector navigator (0–15 m, 0–11 s). Cone-following at cruise speed."""
from __future__ import annotations
from src.planner.planner import Planner


class SectorRunway:
    SPEED: float = 0.7

    def __init__(self, controller=None) -> None:
        self._controller = controller
        self._planner    = Planner(base_speed=self.SPEED)

    def process(self, frame: dict) -> dict:
        perception = frame.get("perception", {"cones": [], "gap_center_x": 0.0})
        vy, steer  = self._planner.plan(perception)
        vy         = self.SPEED
        return {"sector": "runway", "vy": vy, "steer": steer}
