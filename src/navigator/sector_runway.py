import logging
from src.perception.result import PerceptionResult
from src.controller.controller import Controller
from src.safety.safety_layer import SafetyLayer
from src.planner.planner import Planner

log = logging.getLogger(__name__)

RUNWAY_SPEED      = 0.7   # 70% — fast straight sector
RUNWAY_CONE_SPEED = 0.6   # slight reduction when actively steering through cones

# BUG FIX: Competition has RED+YELLOW cones from start to finish line.
# Runway has WIDE cone gates — still need perception-based steering.
# "Drive straight" was wrong — it would crash into the chevron gates.


class RunwaySector:
    """
    Sector 1 (0–15 m): Gate Runway.
    Wide chevron cone gates — drive fast but still follow the cone gap.
    Cones run the entire 75 m track, so perception is ALWAYS used.
    """

    def __init__(self, controller: Controller, safety: SafetyLayer):
        self.controller = controller
        self.safety     = safety
        self._planner   = Planner()

    def run(self, perception: PerceptionResult, imu: dict) -> None:
        """
        Drive fast through the runway while following the cone gates.
        Gates are wide here so steer is small — robot stays near full speed.
        """
        _, steer = self._planner.plan(perception)

        # Speed is high on the runway but we still respect cone steering
        self.controller.drive(vy=RUNWAY_SPEED, steer=steer)
