import logging
from src.hal.interface import HardwareInterface
from src.safety.safety_layer import SafetyLayer
from src.controller.ballast_kinematics import BallastKinematics
from config.settings import CRUISE_SPEED_MS, MAX_TILT_DEG

log = logging.getLogger(__name__)

JARVIS_MAX_POWER = 0.5   # cap drive power when Gemini is in control


class Controller:
    """
    Translates high-level (vy, steer) demands into drive power + ballast position.

    vy    : forward speed fraction, 0.0 to 1.0 (negative = reverse)
    steer : lateral demand, -1.0 (full left) to +1.0 (full right)

    IMPORTANT for the new design:
    - Both vy and steer go through SafetyLayer first.
    - The robot MUST be moving forward to steer (ballast only works while rolling).
    - Reverse is possible but steering is reversed — avoid if possible.
    """

    def __init__(self, hal: HardwareInterface, safety: SafetyLayer):
        self.hal    = hal
        self.safety = safety
        self.kin    = BallastKinematics()

    def drive(self, vy: float, steer: float, jarvis_mode: bool = False) -> bool:
        """
        Send a drive command.

        Args:
            vy          : forward fraction, -1.0 to +1.0
            steer       : steering demand, -1.0 to +1.0
            jarvis_mode : cap power to JARVIS_MAX_POWER if True

        Returns:
            True if command was accepted, False if blocked by safety.
        """
        if self.safety.emergency_stopped:
            return False

        # Cap power in JARVIS mode
        if jarvis_mode:
            vy = max(-JARVIS_MAX_POWER, min(JARVIS_MAX_POWER, vy))

        # Clamp both
        vy    = max(-1.0, min(1.0, vy))
        steer = max(-1.0, min(1.0, steer))

        # Safety tilt check (uses IMU)
        imu = self.hal.read_imu()
        tilt = max(abs(imu.get("roll", 0.0)), abs(imu.get("pitch", 0.0)))
        if tilt > MAX_TILT_DEG:
            log.warning("[CTRL] Tilt %.1f° exceeds limit — emergency stop!", tilt)
            self.safety.emergency_stop()
            return False

        # Send drive power and ballast command
        ballast = self.kin.steer_to_ballast(steer)
        self.hal.set_drive_power(vy)
        self.hal.set_ballast_position(ballast)

        # Reset watchdog
        self.safety.last_command_time = __import__("time").monotonic()
        return True

    def stop(self) -> None:
        """Stop all motion — drive to zero, centre the ballast."""
        self.hal.set_drive_power(0.0)
        self.hal.set_ballast_position(0.0)
