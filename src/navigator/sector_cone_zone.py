import logging
from src.perception.result import PerceptionResult
from src.controller.controller import Controller
from src.safety.safety_layer import SafetyLayer
from src.planner.planner import Planner

log=logging.getLogger(__name__)

CONE_ZONE_SPEED=0.45 # moderate — accuracy matters more than speed here
NARROW_GAP_SPEED=0.25  # slow down when the gap is tight

class ConeZoneSector:
    """
    Sector 3 (35–55 m): Wrecking Zone with RED (right) and YELLOW (left) cones.
    Uses perception to steer through the gap. Avoids +5s penalties.
    """
    def __init__(self,controller:Controller,safety:SafetyLayer):
        self.controller=controller
        self.safety=safety
        self._planner=Planner()

    def run(self,perception:PerceptionResult,imu:dict)->None:
        vy,steer=self._planner.plan(perception)

        # Override vy based on gap width for extra caution
        if perception.gap_width < 150:
            vy=NARROW_GAP_SPEED
            log.debug("[CONE] Narrow gap (%.0fpx) — slowing to %.0f%%", perception.gap_width, vy * 100)
            
        else:
            vy=CONE_ZONE_SPEED

        self.controller.drive(vy=vy,steer=steer)
        