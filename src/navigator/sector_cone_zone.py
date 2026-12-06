"""
Cone Zone sector navigator (35–55 m, 51–95 s).
Steer amplified ×1.5 for tight cone spacing. Speed 0.45.
"""
from __future__ import annotations
from src.planner.planner import Planner

STEER_AMP           = 1.5
ANTICIPATION_THRESH = 0.3


class SectorConeZone:
    SPEED: float = 0.45

    def __init__(self, controller=None) -> None:
        self._controller = controller
        self._planner    = Planner(base_speed=self.SPEED)

    def process(self, frame: dict) -> dict:
        perception = frame.get("perception", {"cones": [], "gap_center_x": 0.0})
        gap_cx: float = perception.get("gap_center_x", 0.0)

        _, steer = self._planner.plan(perception)

        if abs(gap_cx) > ANTICIPATION_THRESH:
            early_correction = gap_cx * STEER_AMP
            steer = early_correction if abs(early_correction) > abs(steer * STEER_AMP) else steer * STEER_AMP
        else:
            steer = steer * STEER_AMP

        steer = max(-1.0, min(1.0, steer))
        return {"sector": "cone_zone", "vy": self.SPEED, "steer": steer}
