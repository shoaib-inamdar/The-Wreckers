"""
Ramp sector navigator (15–35 m, 11–51 s).
Reduced speed for incline. If IMU pitch > 15° → speed drops to 0.3.
"""
from __future__ import annotations
from src.planner.planner import Planner


class SectorRamp:
    SPEED_NORMAL: float = 0.5
    SPEED_STEEP:  float = 0.3
    PITCH_THRESHOLD_DEG: float = 15.0

    def __init__(self, controller=None) -> None:
        self._controller = controller
        self._planner    = Planner(base_speed=self.SPEED_NORMAL)

    def process(self, frame: dict) -> dict:
        perception = frame.get("perception", {"cones": [], "gap_center_x": 0.0})
        imu        = frame.get("imu", {})
        pitch_deg: float = imu.get("pitch", 0.0)   # key is "pitch" not "pitch_deg"

        _, steer = self._planner.plan(perception)
        vy = self.SPEED_STEEP if abs(pitch_deg) > self.PITCH_THRESHOLD_DEG else self.SPEED_NORMAL

        return {"sector": "ramp", "vy": vy, "steer": steer}
