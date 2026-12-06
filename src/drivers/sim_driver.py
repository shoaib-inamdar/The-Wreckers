import math
import time
import numpy as np
import logging
from src.hal.interface import HardwareInterface
from config.settings import (
    SHELL_RADIUS_M, BALLAST_TRAVEL_M, BALLAST_MASS_KG,
    TOTAL_MASS_KG, COG_DEPTH_M, CRUISE_SPEED_MS,
)

log = logging.getLogger(__name__)


class SimDriver(HardwareInterface):
    """
    Physics-based simulation of the chain-drive + ballast-steering robot.

    State tracked:
        _power          : commanded drive power (-1 to +1)
        _ballast_pos    : normalised ballast position (-1 to +1)
        _lean_angle_deg : computed roll/lean from ballast (degrees)
        _speed_ms       : estimated forward speed (m/s)
        _yaw_deg        : accumulated heading (degrees)
        _pitch_deg      : pendulum swing angle (degrees)
    """

    def __init__(self):
        self._power          = 0.0
        self._ballast_pos    = 0.0   # -1.0 to +1.0
        self._lean_angle_deg = 0.0
        self._speed_ms       = 0.0
        self._yaw_deg        = 0.0
        self._pitch_deg      = 0.0
        self._last_time      = time.monotonic()
        log.info("[SIM] SimDriver ready — chain+ballast physics model")

    def set_drive_power(self, power: float) -> None:
        self._power = max(-1.0, min(1.0, power))
        self._speed_ms = self._power * CRUISE_SPEED_MS
        # Pendulum pitch: at cruise (~11% reduction), pitch ≈ 4.6°
        self._pitch_deg = self._power * 5.0
        self._update_state()
        log.debug("[SIM] Drive power=%.2f  speed=%.2f m/s", self._power, self._speed_ms)

    def set_ballast_position(self, position: float) -> None:
        self._ballast_pos = max(-1.0, min(1.0, position))
        self._update_state()
        log.debug("[SIM] Ballast=%.2f  lean=%.1f°", self._ballast_pos, self._lean_angle_deg)

    def _update_state(self) -> None:
        """
        Recompute lean angle and yaw rate from current power + ballast state.

        Physics (from design doc §9 and Ren et al. 2023):
            s     = ballast_pos × BALLAST_TRAVEL_M          (metres)
            Δ_cog = BALLAST_MASS_KG × s / TOTAL_MASS_KG     (CoG lateral shift)
            φ     = atan(Δ_cog / COG_DEPTH_M)               (lean angle, radians)
            ω_yaw = speed × tan(φ) / SHELL_RADIUS_M         (yaw rate, rad/s)
        """
        now = time.monotonic()
        dt  = now - self._last_time
        self._last_time = now

        s       = self._ballast_pos * BALLAST_TRAVEL_M
        delta   = BALLAST_MASS_KG * s / TOTAL_MASS_KG
        phi_rad = math.atan2(delta, COG_DEPTH_M)

        self._lean_angle_deg = math.degrees(phi_rad)

        if abs(self._speed_ms) > 0.01:
            yaw_rate_rads = self._speed_ms * math.tan(phi_rad) / SHELL_RADIUS_M
            self._yaw_deg += math.degrees(yaw_rate_rads) * dt

    def read_imu(self) -> dict:
        return {
            "roll":  self._lean_angle_deg,
            "pitch": self._pitch_deg,
            "yaw":   self._yaw_deg,
            "ax":    0.0,
            "ay":    0.0,
            "az":    9.81,
        }

    def get_camera_frame(self) -> np.ndarray:
        """Return black frame — camera not simulated."""
        return np.zeros((480, 640, 3), dtype=np.uint8)

    def update_display(self, mode: str, battery_v: float) -> None:
        print(f"[DISPLAY] Mode:{mode:<10}  Battery:{battery_v:.1f}V")

    def shutdown(self) -> None:
        self._power       = 0.0
        self._ballast_pos = 0.0
        self._speed_ms    = 0.0
        log.info("[SIM] Shutdown — all motors stopped.")

    # ── Convenience properties for tests ──────────────────────────────────────
    @property
    def current_speed_ms(self) -> float:
        return self._speed_ms

    @property
    def lean_angle_deg(self) -> float:
        return self._lean_angle_deg

    @property
    def yaw_deg(self) -> float:
        return self._yaw_deg
