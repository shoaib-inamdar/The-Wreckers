"""
CourseNavigator — top-level FSM that selects the active sector navigator
based on elapsed time and feeds smoothed commands to the Controller.

Sector time map (seconds since run start):
  0  – 11  : Runway   (15 m at 1.34 m/s ≈ 11 s)
  11 – 51  : Ramp     (20 m at 0.5  m/s ≈ 40 s)
  51 – 95  : Cone Zone(20 m at 0.45 m/s ≈ 44 s)
  95 – ∞   : Pendulum (20 m, variable)
"""
from __future__ import annotations

import time
from typing import Any

from src.navigator.sector_runway import SectorRunway
from src.navigator.sector_ramp import SectorRamp
from src.navigator.sector_cone_zone import SectorConeZone
from src.navigator.sector_pendulum import SectorPendulum
from src.navigator.steering_smoother import SteeringSmoother

SECTOR_TIMES: dict[str, tuple[float, float]] = {
    "runway": (0.0, 11.0),
    "ramp": (11.0, 51.0),
    "cone_zone": (51.0, 95.0),
    "pendulum": (95.0, float("inf")),
}


class CourseNavigator:
    """
    Selects the correct sector navigator and applies steer smoothing.

    Parameters
    ----------
    controller : Controller
        Instantiated Controller from src.controller.controller.
    dt : float
        Control-loop timestep in seconds (default 0.05 s = 20 Hz).
    """

    def __init__(
        self,
        controller: Any,
        dt: float = 0.05
    ) -> None:

        if dt <= 0:
            raise ValueError("dt must be greater than zero")

        self._controller = controller
        self._dt = dt
        self._start_time: float | None = None

        self._sectors: dict[str, Any] = {
            "runway": SectorRunway(controller),
            "ramp": SectorRamp(controller),
            "cone_zone": SectorConeZone(controller),
            "pendulum": SectorPendulum(controller),
        }

        
        self._smoother = SteeringSmoother(dt=dt)

        self._current_sector: str = "runway"

    def start(self) -> None:
        """Start course timing and reset steering."""
        self._start_time = time.monotonic()
        self._smoother.reset()
        self._current_sector = "runway"

    def _elapsed(self) -> float:
        """Return elapsed time since course start."""
        if self._start_time is None:
            return 0.0

        return time.monotonic() - self._start_time

    def _select_sector(self, elapsed: float) -> str:
        """Select active sector using elapsed time."""

        for name, (t_start, t_end) in SECTOR_TIMES.items():
            if t_start <= elapsed < t_end:
                return name

        return "pendulum"

    def update(self, frame: dict) -> dict:
        """
        Run one control tick.

        1. Determine current sector from elapsed time.
        2. Call sector.process(frame) → (vy, steer_raw).
        3. Smooth steer through SteeringSmoother.
        4. Call controller.drive(vy, steer_smooth).
        5. Return status dict.

        Parameters
        ----------
        frame : dict
            Sensor frame passed to the sector navigator.

        Returns
        -------
        dict  {sector, vy, steer_raw, steer_smooth, elapsed}
        """

    
        elapsed = self._elapsed()
        sector_name = self._select_sector(elapsed)
        self._current_sector = sector_name

        result = self._sectors[sector_name].process(frame)

       
        vy = float(result.get("vy", 0.0))
        steer_raw = float(result.get("steer", 0.0))
        steer_smooth = self._smoother.update(steer_raw)

      
        if self._controller is not None:
            self._controller.drive(vy, steer_smooth)

        
        return {
            "sector": sector_name,
            "elapsed": elapsed,
            "vy": vy,
            "steer_raw": steer_raw,
            "steer_smooth": steer_smooth,
        }

    @property
    def current_sector(self) -> str:
        """Return currently active sector."""
        return self._current_sector
