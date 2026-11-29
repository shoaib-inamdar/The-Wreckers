
import logging
import numpy as np
from typing import Optional

from src.hal.interface import HardwareInterface
from src.drivers.mpu6050_imu import MPU6050Imu
from src.drivers.lcd_driver import LcdDriver

from config.settings import (
    MPU6050_I2C_ADDR,
    MPU6050_I2C_BUS,
    MOTOR_LEFT_PWM,
    MOTOR_LEFT_DIR,
    MOTOR_RIGHT_PWM,
    MOTOR_RIGHT_DIR,
    MOTOR_BALLAST_PWM,
    MOTOR_BALLAST_DIR,
    PWM_FREQUENCY,
)

log = logging.getLogger(__name__)

try:
    import pigpio
    _PIGPIO = True
except ImportError:
    _PIGPIO = False
    log.warning("[REAL] pigpio not available — running without motors")


def _set_pwm(pi, pwm_pin: int, dir_pin: int, value: float) -> None:
    """
    Set motor direction and PWM duty cycle.

    value: -1.0 to +1.0
    """

    value = max(-1.0, min(1.0, value))

    fwd = value >= 0
    duty = int(abs(value) * 255)

    pi.write(dir_pin, 1 if fwd else 0)
    pi.set_PWM_dutycycle(pwm_pin, duty)


class RealDriver(HardwareInterface):
    """
    Real hardware driver for the chain-drive + ballast-steering robot.

    Left side motors (GPIO12/16) and right side motors (GPIO13/20) are both
    driven at the same power level — they share the same shell through the plates.

    Ballast motor (GPIO18/25) drives the lead screw.
    Positive position → ballast moves right → lean right → turn right.
    """

    def __init__(self):

        self._imu = MPU6050Imu(
            bus_num=MPU6050_I2C_BUS,
            addr=MPU6050_I2C_ADDR
        )

        self._imu.calibrate()

        self._lcd = LcdDriver()

        self._ballast_position = 0.0

        if _PIGPIO:

            self._pi = pigpio.pi()

            if not self._pi.connected:
                raise RuntimeError(
                    "pigpio daemon not running! Run: sudo pigpiod"
                )

            motors = [
                (MOTOR_LEFT_PWM, MOTOR_LEFT_DIR),
                (MOTOR_RIGHT_PWM, MOTOR_RIGHT_DIR),
                (MOTOR_BALLAST_PWM, MOTOR_BALLAST_DIR),
            ]

            for pwm, direction in motors:

                self._pi.set_PWM_frequency(
                    pwm,
                    PWM_FREQUENCY
                )

                self._pi.set_mode(
                    direction,
                    pigpio.OUTPUT
                )

            log.info("[REAL] pigpio motor driver ready.")

        else:
            self._pi = None

        log.info("[REAL] RealDriver initialised.")

    def set_drive_power(self, power: float) -> None:
        """Drive all 4 motors (left pair + right pair) at the same power."""

        power = max(-1.0, min(1.0, power))

        if self._pi is None:
            log.debug(
                "[REAL] Motors skipped: power=%.2f",
                power
            )
            return

        _set_pwm(
            self._pi,
            MOTOR_LEFT_PWM,
            MOTOR_LEFT_DIR,
            power
        )

        _set_pwm(
            self._pi,
            MOTOR_RIGHT_PWM,
            MOTOR_RIGHT_DIR,
            power
        )

        log.debug("[REAL] Drive power=%.2f", power)

    def set_ballast_position(self, position: float) -> None:
        """
        Command ballast motor toward the target position.
        On real hardware this would use encoder feedback for closed-loop control.
        For now: open-loop — drive toward target, stop after a fixed time.
        Replace with PID + encoder in Phase 13 if needed.
        """

        position = max(-1.0, min(1.0, position))

        if self._pi is None:
            self._ballast_position = position
            return

        delta = position - self._ballast_position

        ballast_power = max(
            -0.5,
            min(0.5, delta * 2.0)
        )

        _set_pwm(
            self._pi,
            MOTOR_BALLAST_PWM,
            MOTOR_BALLAST_DIR,
            ballast_power
        )

        self._ballast_position = position

        log.debug(
            "[REAL] Ballast command=%.2f estimated_pos=%.2f",
            position,
            self._ballast_position
        )

    def read_imu(self) -> dict:
        """Read IMU sensor data."""
        return self._imu.read()

    def get_camera_frame(self) -> Optional[np.ndarray]:
        """
        Camera is not implemented yet.
        """

        raise NotImplementedError(
            "Camera not wired — add picamera2 code here"
        )

    def update_display(self, mode: str, battery_v: float) -> None:
        """Update LCD display."""
        self._lcd.show(mode, battery_v)

    def shutdown(self) -> None:
        """Safely stop hardware components."""

        self.set_drive_power(0.0)
        self.set_ballast_position(0.0)

        if self._pi is not None:
            self._pi.stop()

        self._lcd.close()
        self._imu.close()

        log.info("[REAL] RealDriver shut down cleanly.")
