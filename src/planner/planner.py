"""
Planner — converts perception results into (vy, steer) drive commands.

Perception dict schema
----------------------
{
    "cones": [
        {"color": "red"|"yellow", "cx": float, "cy": float, "area": float},
        ...
    ],
    "gap_center_x": float   # normalised -1..+1; 0 = image centre
}

Output
------
(vy: float, steer: float)
    vy    — forward speed, 0.0–1.0
    steer — lateral demand, -1.0 (full left) to +1.0 (full right)

Steer sign:
    steer > 0 → ballast right → lean right → turn RIGHT
    steer < 0 → ballast left  → lean left  → turn LEFT
    RED cone = right boundary → robot drifting right → steer LEFT (negative)
    YELLOW cone = left boundary → robot drifting left → steer RIGHT (positive)
"""

from __future__ import annotations
from typing import Any

DEAD_BAND = 0.05  # ignore |steer_error| smaller than this


class Planner:
    """Proportional cone-following planner."""

    def __init__(self, base_speed: float = 0.7) -> None:
        self._base_speed = base_speed

    def plan(self, perception: dict[str, Any]) -> tuple[float, float]:
        """
        Compute (vy, steer) from a perception result.

        Returns
        -------
        (vy, steer) : tuple[float, float]
        """
        cones: list[dict] = perception.get("cones", [])
        gap_cx: float     = perception.get("gap_center_x", 0.0)

        red_cones    = [c for c in cones if c.get("color") == "red"]
        yellow_cones = [c for c in cones if c.get("color") == "yellow"]

        steer = self._compute_steer(red_cones, yellow_cones, gap_cx)
        vy    = self._base_speed
        return (vy, steer)

    def _compute_steer(
        self,
        red_cones: list[dict],
        yellow_cones: list[dict],
        gap_cx: float,
    ) -> float:
        if red_cones and yellow_cones:
            steer = gap_cx
        elif red_cones:
            closest = max(red_cones, key=lambda c: c.get("area", 0.0))
            cx      = closest.get("cx", 0.0)
            steer   = -cx   # cx near +1 → boundary close right → steer left
        elif yellow_cones:
            closest = max(yellow_cones, key=lambda c: c.get("area", 0.0))
            cx      = closest.get("cx", 0.0)
            steer   = -cx   # cx near -1 → boundary close left → steer right
        else:
            steer = gap_cx

        if abs(steer) < DEAD_BAND:
            steer = 0.0

        return max(-1.0, min(1.0, steer))
