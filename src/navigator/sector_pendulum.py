"""
Pendulum sector navigator (55–75 m, 95 s onward).
Stop-and-burst: wait 1.5 s, burst 0.8 s at vy=0.8, repeat.
"""
from __future__ import annotations
import time

BURST_DURATION_S: float = 0.8
WAIT_DURATION_S:  float = 1.5
BURST_SPEED:      float = 0.8
WAIT_SPEED:       float = 0.0


class SectorPendulum:
    def __init__(self, controller=None) -> None:
        self._controller  = controller
        self._phase: str  = "wait"
        self._phase_start = time.monotonic()

    def _elapsed_in_phase(self) -> float:
        return time.monotonic() - self._phase_start

    def _switch_phase(self, new_phase: str) -> None:
        self._phase       = new_phase
        self._phase_start = time.monotonic()

    def process(self, frame: dict) -> dict:
        elapsed = self._elapsed_in_phase()

        if self._phase == "wait":
            if elapsed >= WAIT_DURATION_S:
                self._switch_phase("burst")
            vy, steer = WAIT_SPEED, 0.0
        else:
            if elapsed >= BURST_DURATION_S:
                self._switch_phase("wait")
            vy, steer = BURST_SPEED, 0.0

        return {"sector": "pendulum", "vy": vy, "steer": steer, "phase": self._phase}
