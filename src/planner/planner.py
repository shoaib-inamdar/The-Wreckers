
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
    vy    — forward speed, 0.0–1.0 (caller sets sector speed)
    steer — lateral demand, -1.0 (full left) to +1.0 (full right)
"""

from __future__ import annotations

from typing import Any


DEAD_BAND = 0.05


class Planner:
    """
    Proportional cone-following planner.

    The planner does **not** know about the physical ballast; it outputs a
    normalised steer in [-1, 1].  The CourseNavigator feeds that through a
    SteeringSmoother before sending it to the Controller.
    """

    def __init__(self, base_speed: float = 0.7) -> None:
        """
        Parameters
        ----------
        base_speed : float
            Default forward speed returned when no sector override is active.
        """ 
        if not 0.0 <= base_speed <= 1.0:
            raise ValueError("base_speed must be between 0.0 and 1.0")

        self._base_speed = base_speed

    def plan(self, perception: dict[str, Any]) -> tuple[float, float]:
        """
       ompute (vy, steer) from a perception result.

        Parameters
        ----------
        perception : dict
            See module docstring for schema.

        Returns
        -------
        (vy, steer) : tuple[float, float]
        """

        cones = perception.get("cones", [])
        gap_cx = float(perception.get("gap_center_x", 0.0))

        red_cones = [
            cone for cone in cones
            if cone.get("color") == "red"
        ]

        yellow_cones = [
            cone for cone in cones
            if cone.get("color") == "yellow"
        ]

        steer = self._compute_steer(
            red_cones,
            yellow_cones,
            gap_cx
        )

        vy = self._base_speed

        return vy, steer

    def _compute_steer(
        self,
        red_cones: list[dict],
        yellow_cones: list[dict],
        gap_cx: float,
    ) -> float:
        """
        Core steering logic.

        Priority (highest first):
          1. Both red and yellow present → steer toward gap centre.
          2. Red only  → steer left  (negative).
          3. Yellow only → steer right (positive).
          4. No cones   → use gap_center_x; if also zero, steer=0.

        """

        if red_cones and yellow_cones:
            steer = gap_cx

        elif red_cones:
            closest = max(
                red_cones,
                key=lambda cone: cone.get("area", 0.0)
            )

            cx = float(closest.get("cx", 0.0))
            steer = -cx

        elif yellow_cones:
            closest = max(
                yellow_cones,
                key=lambda cone: cone.get("area", 0.0)
            )

            cx = float(closest.get("cx", 0.0))
            steer = -cx

        else:
            steer = gap_cx
        if abs(steer) < DEAD_BAND:
            steer = 0.0

        steer = max(-1.0, min(1.0, steer))

        return steer
