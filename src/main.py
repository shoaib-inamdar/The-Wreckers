"""
Competition main loop.
Run with:   uv run python src/main.py

COMPETITION_LOCK must be True in config/settings.py for official runs.
"""

import time
import logging
from config.settings import COMPETITION_LOCK, USE_REAL_HARDWARE
from src.drivers.sim_driver import SimDriver
from src.safety.safety_layer import SafetyLayer
from src.safety.mode_machine import ModeStateMachine
from src.controller.controller import Controller
from src.perception.perception import Perception
from src.navigator.course_navigator import CourseNavigator
from src.modes.mode_enum import Mode

logging.basicConfig(level=logging.INFO)
log = logging.getLogger(__name__)

LOOP_HZ = 20   # 20 Hz control loop


def main():
    log.info("=" * 50)
    log.info("  WRECKING BALL — Autonomous Run")
    log.info("  COMPETITION_LOCK = %s", COMPETITION_LOCK)
    log.info("=" * 50)

    # ── Hardware ──────────────────────────────────────────────────────────────
    if USE_REAL_HARDWARE:
        from src.drivers.real_driver import RealDriver
        hal = RealDriver()
    else:
        hal = SimDriver()

    safety     = SafetyLayer(hal)
    mode_fsm   = ModeStateMachine(safety)
    controller = Controller(hal, safety)
    perception = Perception()
    navigator  = CourseNavigator(controller, safety, hal)

    # Switch to NORMAL mode
    mode_fsm.request_mode(Mode.NORMAL)
    hal.update_display("NORMAL", 11.1)

    log.info("[MAIN] Starting course run. Good luck!")
    dt = 1.0 / LOOP_HZ

    try:
        while True:
            frame  = hal.get_camera_frame()
            imu    = hal.read_imu()
            result = perception.process(frame)
            navigator.tick(result, imu)

            # Safety watchdog feed
            safety.tick()

            time.sleep(dt)

    except KeyboardInterrupt:
        log.info("[MAIN] Stopped by user.")
    finally:
        safety.emergency_stop()
        mode_fsm.return_to_safe()
        hal.update_display("SAFE_PARK", 0.0)
        hal.shutdown()
        score = navigator.score()
        log.info("[MAIN] Run complete. Score: %.1f s (%d penalties)",
                 score, navigator._penalties)


if __name__ == "__main__":
    main()