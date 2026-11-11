import logging
from src.perception.result import PerceptionResult
from src.controller.controller import Controller
from src.safety.safety_layer import SafetyLayer
from src.planner.planner import Planner

log = logging.getLogger(__name__)

RAMP_APPROACH_SPEED = 0.4   # slow down before the ramp
RAMP_CLIMB_SPEED    = 0.5   # steady power while climbing
RAMP_PITCH_THRESHOLD = 5.0  # degrees — above this we're on the ramp
MAX_TILT_ABORT = 40.0       # degrees — abort if dangerous sideways tilt


class RampSector:
    """
    Sector 2 (15–35 m): Step-Up Ramps (heights 0.2 / 0.4 / 0.8 ft).
    Cones funnel through gates on the ramps too — keep cone-following active.
    Uses MPU-6050 pitch to detect ramp and adjust speed.
    """

    def __init__(self, controller: Controller, safety: SafetyLayer):
        self.controller  = controller
        self.safety      = safety
        self._planner    = Planner()
        self._on_ramp    = False
        self._ramp_count = 0

    def run(self, perception: PerceptionResult, imu: dict) -> None:
        pitch = imu.get("pitch", 0.0)
        roll  = imu.get("roll",  0.0)

        # Safety: abort if tilting sideways too much (falling off the ramp)
        if abs(roll) > MAX_TILT_ABORT:
            log.warning("[RAMP] Dangerous roll %.1f° — emergency stop!", roll)
            self.safety.emergency_stop()
            return

        # Always get steering from perception (cones are everywhere)
        _, steer = self._planner.plan(perception)

        if abs(pitch) > RAMP_PITCH_THRESHOLD:
            if not self._on_ramp:
                self._on_ramp = True
                self._ramp_count += 1
                log.info("[RAMP] Ramp %d detected (pitch=%.1f°) — climbing.", self._ramp_count, pitch)
            self.controller.drive(vy=RAMP_CLIMB_SPEED, steer=steer)
        else:
            if self._on_ramp:
                self._on_ramp = False
                log.info("[RAMP] Ramp %d cleared.", self._ramp_count)
            self.controller.drive(vy=RAMP_APPROACH_SPEED, steer=steer)
