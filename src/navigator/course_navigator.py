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

from src.navigator.sector_runway     import SectorRunway
from src.navigator.sector_ramp      import SectorRamp
from src.navigator.sector_cone_zone  import SectorConeZone
from src.navigator.sector_pendulum   import SectorPendulum
from src.navigator.steering_smoother import SteeringSmoother

# Sector time boundaries (seconds)
SECTOR_TIMES: dict[str, tuple[float, float]] = {
    "runway":    (0.0,  11.0),
    "ramp":      (11.0, 51.0),
    "cone_zone": (51.0, 95.0),
    "pendulum":  (95.0, 9999.0),
}


class CourseNavigator:
    """
    Selects the correct sector navigator and applies steer smoothing.

    Can be used in two ways:
      1. update(frame) — full frame-driven loop (Phase 12 style)
      2. step(dt)      — time-step driven (for integration tests)
    """

    def __init__(self, controller: Any = None, dt: float = 0.05,
                 hal=None, perception=None, imu=None) -> None:
        self._controller = controller
        self._dt         = dt
        self._hal        = hal
        self._perception = perception
        self._imu        = imu
        self._start_time: float | None = None
        self._penalties  = 0   # incremented by sector navigators for rule violations

        self._sectors: dict[str, Any] = {
            "runway":    SectorRunway(controller),
            "ramp":      SectorRamp(controller),
            "cone_zone": SectorConeZone(controller),
            "pendulum":  SectorPendulum(controller),
        }

        self._smoother        = SteeringSmoother(dt=dt)
        self._current_sector  = "runway"

    def start(self) -> None:
        """Call once before the first update() to begin timing."""
        self._start_time = time.monotonic()
        self._smoother.reset()

    def _elapsed(self) -> float:
        if self._start_time is None:
            return 0.0
        return time.monotonic() - self._start_time

    def _select_sector(self, elapsed: float) -> str:
        for name, (t_start, t_end) in SECTOR_TIMES.items():
            if t_start <= elapsed < t_end:
                return name
        return "pendulum"

    def update(self, frame: dict) -> dict:
        """Run one control tick (frame-driven)."""
        if self._start_time is None:
            self.start()

        elapsed      = self._elapsed()
        sector_name  = self._select_sector(elapsed)
        self._current_sector = sector_name

        result      = self._sectors[sector_name].process(frame)
        vy          = result.get("vy", 0.0)
        steer_raw   = result.get("steer", 0.0)
        steer_smooth = self._smoother.update(steer_raw)

        if self._controller is not None:
            self._controller.drive(vy, steer_smooth)

        return {
            "sector":       sector_name,
            "elapsed":      elapsed,
            "vy":           vy,
            "steer_raw":    steer_raw,
            "steer_smooth": steer_smooth,
        }

    def step(self, dt: float = 0.05) -> None:
        """Time-step driven tick (for integration tests without a real frame)."""
        if self._start_time is None:
            self.start()
        frame = {"perception": {"cones": [], "gap_center_x": 0.0},
                 "imu": {"pitch": 0.0, "roll": 0.0, "yaw": 0.0}}
        self.update(frame)

    def stop(self) -> None:
        if self._controller is not None:
            self._controller.stop()

    def run(self) -> None:
        """Block and run navigator until stopped."""
        self.start()
        import time as _time
        while True:
            self.step(self._dt)
            _time.sleep(self._dt)

    @property
    def current_sector(self) -> str:
        return self._current_sector

    def score(self) -> float:
        """Return elapsed time (seconds) as the run score. Lower is better."""
        if self._start_time is None:
            return 0.0
        return time.monotonic() - self._start_time
