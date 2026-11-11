import logging
import math
import time
from src.perception.result import PerceptionResult
from src.controller.controller import Controller
from src.safety.safety_layer import SafetyLayer
from src.planner.planner import Planner

log = logging.getLogger(__name__)

PENDULUM_PERIOD_S    = 2.0   # seconds for one full swing — MEASURE AT VENUE
PENDULUM_BURST_SPEED = 0.8   # fast burst when gap is open
PENDULUM_WAIT_SPEED  = 0.0   # stop and wait for the swing

# Window of opportunity: fraction of period where the pendulum is out of the way
SAFE_WINDOW_START = 0.1
SAFE_WINDOW_END   = 0.4

# After bursting for this many seconds, consider ourselves past the pendulum
BURST_CLEAR_S = 1.2


class PendulumSector:
    """
    Sector 4 (55–75 m): Pendulum Gauntlet.

    Strategy:
        1. Approach using cone steering (cones still present).
        2. Stop just before the pendulum.
        3. Time the swing cycle. When in safe window → burst through.
        4. After crossing, resume cone-following to the finish line.
    """

    def __init__(self, controller: Controller, safety: SafetyLayer):
        self.controller     = controller
        self.safety         = safety
        self._planner       = Planner()
        self._entry_time    = None
        self._burst_start   = None
        self._passed        = False

    def run(self, perception: PerceptionResult, imu: dict) -> None:
        if self._entry_time is None:
            self._entry_time = time.monotonic()
            log.info("[PENDULUM] Entered. Period=%.1fs.", PENDULUM_PERIOD_S)

        # Always get lateral steering from cones
        _, steer = self._planner.plan(perception)

        if self._passed:
            # Already through — sprint to finish, still follow cones
            self.controller.drive(vy=0.75, steer=steer)
            return

        elapsed = time.monotonic() - self._entry_time
        phase   = (elapsed % PENDULUM_PERIOD_S) / PENDULUM_PERIOD_S   # 0.0–1.0

        in_safe_window = SAFE_WINDOW_START <= phase <= SAFE_WINDOW_END

        if in_safe_window:
            if self._burst_start is None:
                self._burst_start = time.monotonic()
                log.info("[PENDULUM] Safe window open (phase=%.2f) — BURST!", phase)
            self.controller.drive(vy=PENDULUM_BURST_SPEED, steer=steer)

            # Mark as passed after bursting long enough to clear the pendulum
            if (time.monotonic() - self._burst_start) > BURST_CLEAR_S:
                self._passed = True
                log.info("[PENDULUM] Cleared! Sprinting to finish line.")
        else:
            # Safe window closed — stop and wait for next cycle
            self._burst_start = None   # reset so we re-evaluate each window
            self.controller.drive(vy=PENDULUM_WAIT_SPEED, steer=0.0)
            log.debug("[PENDULUM] Waiting… phase=%.2f", phase)
