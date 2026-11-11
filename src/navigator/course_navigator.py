import logging
import time
from src.perception.result import PerceptionResult
from src.controller.controller import Controller
from src.safety.safety_layer import SafetyLayer
from src.safety.mode_machine import ModeStateMachine
from src.navigator.sector_runway import RunwaySector
from src.navigator.sector_ramp import RampSector
from src.navigator.sector_cone_zone import ConeZoneSector   # BUG FIX: typo "secotr" → "sector"
from src.navigator.sector_pendulum import PendulumSector

log=logging.getLogger(__name__)

SECTOR_DISTANCES={
    "runway":(0.0,15.0),
    "ramp":(15.0,35.0),
    "cone_zone":(35.0,55.0),
    "pendulum":(55.0,75.0),
}

class CourseNavigator:
    """
    Top-level course state machine.
    Tracks position, selects the active sector handler, and runs it.

    Usage:
        nav = CourseNavigator(controller, safety, imu_reader)
        while running:
            frame  = hal.get_camera_frame()
            result = perception.process(frame)
            nav.tick(result, imu=hal.read_imu())
    """
    def __init__(self,controller:Controller,safety:SafetyLayer,hal):
        self.controller=controller
        self.safety=safety
        self.hal=hal

        self._distance_m=0.0 # estimated distance travelled (from encoder/time)
        self._start_time=time.monotonic()
        self._penalties=0

        self._sectors={
            "runway":RunwaySector(controller,safety),
            "ramp":RampSector(controller,safety),
            "cone_zone":ConeZoneSector(controller,safety),
            "pendulum":PendulumSector(controller,safety)
        }
        self._current_sector="runway"
        log.info("[NAV] CourseNavigator ready. Starting in runway sector.")

    def tick(self,perception:PerceptionResult,imu:dict)->None:
        """
        Call this every loop iteration (~20 Hz).
        Reads IMU for ramp detection, updates sector, delegates to handler.
        """
        self._update_sector(imu)
        handler=self._sectors[self._current_sector]
        handler.run(perception,imu)

    def _update_sector(self,imu:dict)->None:
        """
        Simple time-based sector progression (replace with encoder odometry on Phase 10).
        Each sector has a known minimum duration at NORMAL_SPEED = 0.5 m/s.
        """
        elapsed=time.monotonic()-self._start_time

        # Ramp sector: also confirm with pitch sensor (pitch > 5° = on a ramp)

        on_ramp=abs(imu.get("pitch",0.0)) > 5.0

        if elapsed<30.0:
            new_sector="runway"
        elif elapsed<70.0 or on_ramp:
            new_sector="ramp"
        elif elapsed<110.0:
            new_sector="cone_zone"
        else:
            new_sector="pendulum"

        if new_sector !=self._current_sector:
            log.info("[NAV] Sector change: %s → %s (t=%.1fs)",
                     self._current_sector, new_sector, elapsed)
            self._current_sector=new_sector

    def elapsed_seconds(self)->float:
        return time.monotonic()-self._start_time

    def add_penalty(self)->None:
        self._penalties+=1
        log.warning("[NAV] Cone contact! Penalties: %d (+5s each)", self._penalties)

    def score(self)->float:
        """Raw time +5s per cone penalty"""
        return self.elapsed_seconds()+self._penalties*5.0

        