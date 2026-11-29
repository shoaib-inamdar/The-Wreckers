"""
Pendulum sector navigator (55–75 m, 95 s onward).

Strategy: stop-and-burst.
  - Wait for the pendulum to swing to the side (wait phase: 1.5 s).
  - Burst through the gap at vy=0.8, steer=0 (burst phase: 0.8 s).
  - Repeat until the sector is complete.

The navigator does NOT use the camera for pendulum detection in this
implementation; it relies purely on timing.  A future phase can add
computer-vision pendulum tracking.
"""

from __future__ import annotations
import time


BURST_DURATION_S: float = 0.8
WAIT_DURATION_S: float = 1.5
BURST_SPEED: float = 0.8
WAIT_SPEED: float = 0.0


class SectorPendulum:
    """Stop-and-burst pendulum avoidance navigator."""

    def __init__(self, controller=None) -> None:
        """
        Initialize pendulum navigator.

        Args:
            controller: Optional injected Controller reference.
        """
        self._controller = controller

        self._phase: str = "wait"
        self._phase_start: float = time.monotonic()

    def _elapsed_in_phase(self) -> float:
        """Return elapsed time in the current phase."""
        return time.monotonic() - self._phase_start

    def _switch_phase(self, new_phase: str) -> None:
        """Switch between wait and burst phases."""
        self._phase = new_phase
        self._phase_start = time.monotonic()

    def process(self, frame: dict) -> dict:
        """
        Parameters
        ----------
        frame : dict
            Not used in timing-only mode; reserved for future CV integration.

        Returns
        -------
        dict  {"sector": "pendulum", "vy": float, "steer": float,
               "phase": str}
        """

        elapsed = self._elapsed_in_phase()

        if self._phase == "wait":

            if elapsed >= WAIT_DURATION_S:
                self._switch_phase("burst")
                vy = BURST_SPEED
                steer = 0.0
            else:
                vy = WAIT_SPEED
                steer = 0.0

        else:  

            if elapsed >= BURST_DURATION_S:
                self._switch_phase("wait")
                vy = WAIT_SPEED
                steer = 0.0
            else:
                vy = BURST_SPEED
                steer = 0.0

        return {
            "sector": "pendulum",
            "vy": vy,
            "steer": steer,
            "phase": self._phase,
        }