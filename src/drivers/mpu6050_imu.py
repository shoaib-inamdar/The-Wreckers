
"""
MPU-6050 IMU driver for Raspberry Pi (direct I2C).

Thread-safe. Runs a background thread at 50 Hz.
Returns: {"roll", "pitch", "yaw", "ax", "ay", "az"}

Install: uv add smbus2
Verify wiring: i2cdetect -y 1 (should show '68')
"""

import math
import threading
import time
import logging
from typing import Optional

try:
    import smbus2
    _SMBUS_AVAILABLE = True
except ImportError:
    _SMBUS_AVAILABLE = False
    print("[MPU6050] smbus2 not installed — using zero fallback. Run: uv add smbus2")

log = logging.getLogger(__name__)

# Register addresses
_ADDR = 0x68
_REG_PWR_MGMT_1 = 0x6B
_REG_ACCEL_XOUT = 0x3B
_REG_GYRO_XOUT = 0x43

# Scale factors
_ACCEL_SCALE = 16384.0
_GYRO_SCALE = 131.0

# Complementary filter
_ALPHA = 0.98


class MPU6050:
    """Thread-safe MPU-6050 driver with complementary filter."""

    def __init__(self, bus: int = 1, addr: int = _ADDR, hz: float = 50.0):
        self._addr = addr
        self._hz = hz
        self._dt = 1.0 / hz
        self._lock = threading.Lock()

        self._data = {
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": 0.0,
            "ax": 0.0,
            "ay": 0.0,
            "az": 0.0
        }

        self._running = False
        self._thread: Optional[threading.Thread] = None

        if _SMBUS_AVAILABLE:
            self._bus = smbus2.SMBus(bus)
            self._wake()
            log.info(
                "[MPU6050] Ready on I2C bus %d addr 0x%02X",
                bus, addr
            )
        else:
            self._bus = None
            log.warning("[MPU6050] smbus2 missing — returning zeros")

    def _wake(self) -> None:
        """Clear sleep bit to wake MPU-6050."""
        self._bus.write_byte_data(
            self._addr, _REG_PWR_MGMT_1, 0x00
        )
        time.sleep(0.1)

    def _read_raw(self) -> tuple:
        """Read 14 bytes from ACCEL_XOUT onward."""
        raw = self._bus.read_i2c_block_data(
            self._addr, _REG_ACCEL_XOUT, 14
        )

        def to_int16(high, low):
            val = (high << 8) | low
            return val - 65536 if val >= 32768 else val

        ax = to_int16(raw[0], raw[1]) / _ACCEL_SCALE
        ay = to_int16(raw[2], raw[3]) / _ACCEL_SCALE
        az = to_int16(raw[4], raw[5]) / _ACCEL_SCALE

        # raw[6], raw[7] = temperature (skip)

        gx = to_int16(raw[8], raw[9]) / _GYRO_SCALE
        gy = to_int16(raw[10], raw[11]) / _GYRO_SCALE
        gz = to_int16(raw[12], raw[13]) / _GYRO_SCALE

        return ax, ay, az, gx, gy, gz

    def _loop(self) -> None:
        roll = pitch = yaw = 0.0

        while self._running:
            t0 = time.monotonic()

            try:
                ax, ay, az, gx, gy, gz = self._read_raw()

                accel_roll = math.degrees(
                    math.atan2(ay, az)
                )

                accel_pitch = math.degrees(
                    math.atan2(-ax, az)
                )

                roll = (
                    _ALPHA * (roll + gx * self._dt)
                    + (1 - _ALPHA) * accel_roll
                )

                pitch = (
                    _ALPHA * (pitch + gy * self._dt)
                    + (1 - _ALPHA) * accel_pitch
                )

                yaw += gz * self._dt

                with self._lock:
                    self._data = {
                        "roll": roll,
                        "pitch": pitch,
                        "yaw": yaw,
                        "ax": ax,
                        "ay": ay,
                        "az": az,
                    }

            except Exception as e:
                log.error("[MPU6050] Read error: %s", e)

            elapsed = time.monotonic() - t0
            sleep_t = self._dt - elapsed

            if sleep_t > 0:
                time.sleep(sleep_t)

    def start(self) -> None:
        """Start background reading thread."""
        if self._running:
            return

        self._running = True
        self._thread = threading.Thread(
            target=self._loop,
            daemon=True,
            name="mpu6050"
        )
        self._thread.start()

    def read(self) -> dict:
        """Return latest IMU reading (thread-safe)."""
        with self._lock:
            return dict(self._data)

    def stop(self) -> None:
        """Stop background thread and close I2C bus."""
        self._running = False

        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)

        if self._bus:
            self._bus.close()
            self._bus = None