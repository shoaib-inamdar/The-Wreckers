"""
src/hal/interface.py — Hardware Abstraction Layer Interface
===========================================================
Abstract base class every hardware driver must implement.
Matches the chain-drive + ballast-steering robot (new design, Nov 2026).
"""

from abc import ABC, abstractmethod
import numpy as np


class HardwareInterface(ABC):
    """
    Contract every hardware driver must follow.

    Drive model:
        - set_drive_power() spins all 4 motors at the same duty cycle.
          The pendulum swing naturally limits speed — no separate speed control.
        - set_ballast_position() moves the ballast block left/right via lead screw.
          This shifts the CoG sideways, leans the sphere, and causes it to turn.

    Coordinate frame (looking from above, robot moving in +x):
        +x = forward
        +z = axle direction (right side of robot is +z when facing forward)
        +y = up
        ballast +1.0 → lean right → turn right
        ballast -1.0 → lean left  → turn left
    """

    @abstractmethod
    def set_drive_power(self, power: float) -> None:
        """
        Set drive power for all 4 chain motors simultaneously.
        power: -1.0 (full reverse) to +1.0 (full forward)
        0.0 = stop
        """

    @abstractmethod
    def set_ballast_position(self, position: float) -> None:
        """
        Command the ballast block to a lateral position.
        position: -1.0 (full left) to +1.0 (full right)
        Maps to: -BALLAST_TRAVEL_M to +BALLAST_TRAVEL_M
        0.0 = centred (drives straight)
        """

    @abstractmethod
    def read_imu(self) -> dict:
        """
        Read MPU-6050 IMU.
        Returns: {roll, pitch, yaw (degrees), ax, ay, az (m/s²)}
        roll  > 0 → tilting right  (ballast pushed right)
        pitch > 0 → nose down      (pendulum swung forward)
        """

    @abstractmethod
    def get_camera_frame(self) -> np.ndarray | None:
        """
        Returns front camera frame as BGR numpy array (H, W, 3) uint8.
        Returns None if no frame available.
        Front camera: 45° above horizontal, 8.6° down-tilt, looks ahead.
        """

    @abstractmethod
    def update_display(self, mode: str, battery_v: float) -> None:
        """Show current mode and battery voltage on LCD."""

    @abstractmethod
    def shutdown(self) -> None:
        """Stop all motors (drive + ballast), release resources."""
