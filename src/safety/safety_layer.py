
import time
import logging

from src.hal.interface import HardwareInterface
from config.settings import MAX_TILT_DEG, WATCHDOG_MS

log = logging.getLogger(__name__)


class SafetyLayer:
    """
    Gate between Controller and HAL.
    All motor commands must pass through here.
    Monitors tilt and watchdog timer.
    """

    def __init__(self, hal: HardwareInterface):
        self.hal = hal
        self.emergency_stopped = False
        self.last_command_time = time.monotonic()

        log.info("[SAFETY] SafetyLayer ready.")

    def emergency_stop(self) -> None:
        """Immediately stop drive and ballast motors."""

        self.hal.set_drive_power(0.0)
        self.hal.set_ballast_position(0.0)

        self.emergency_stopped = True

        log.warning(
            "[SAFETY] EMERGENCY STOP — all motors stopped."
        )

    def reset(self) -> None:
        """Clear emergency stop state."""

        self.emergency_stopped = False
        self.last_command_time = time.monotonic()

        log.info("[SAFETY] Fault cleared — ready.")

    def tick(self) -> None:
        """
        Call regularly (e.g. every 50 ms) to let watchdog fire.
        """

        if self.emergency_stopped:
            return

        elapsed_ms = (
            time.monotonic() - self.last_command_time
        ) * 1000

        if elapsed_ms > WATCHDOG_MS:

            self.hal.set_drive_power(0.0)

            log.warning(
                "[SAFETY] Watchdog fired (%.0f ms) — drive stopped.",
                elapsed_ms
            )

    def set_drive_power(self, power: float) -> None:
        """Send safe drive command."""

        if self.emergency_stopped:
            return

        if abs(self.hal.read_imu()["roll"]) > MAX_TILT_DEG:
            self.emergency_stop()
            return

        power = max(-1.0, min(1.0, power))

        self.hal.set_drive_power(power)
        self.last_command_time = time.monotonic()

    def set_ballast_position(self, position: float) -> None:
        """Send safe ballast command."""

        if self.emergency_stopped:
            return

        position = max(-1.0, min(1.0, position))

        self.hal.set_ballast_position(position)
        self.last_command_time = time.monotonic()
