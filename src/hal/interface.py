from abc import ABC, abstractmethod
import numpy

class HardwareInterface(ABC):
    """
    The contract every hardware driver must follow.
    The robot brain only ever calls these four methods.
    It never knows whether SimDriver or RealDriver is behind them.
    """

    @abstractmethod
    def set_motor_speeds(self,wheel_b:float,wheel_l:float,wheel_r:float)->None:
        """
        Set the speed of the three omni-wheel motors.

        Parameters:
            wheel_b — Back wheel  (θ=90°),        -1.0 to +1.0
            wheel_l — Front-Left wheel (θ=210°),  -1.0 to +1.0
            wheel_r — Front-Right wheel (θ=330°), -1.0 to +1.0

            0.0  → stopped  |  +1.0 → full speed forward  |  -1.0 → full reverse

        Body: just pass
        """

    @abstractmethod
    def read_imu(self)->dict:
        """
        Read the Inertial Measurement Unit.

        Returns a dict with keys:
            "roll"   float  degrees (tilt left/right)
            "pitch"  float  degrees (tilt front/back)
            "yaw"    float  degrees (rotation around vertical)
            "ax"     float  m/s²  acceleration X
            "ay"     float  m/s²  acceleration Y
            "az"     float  m/s²  acceleration Z (9.81 when stationary = gravity)

        Body: just pass
        """

    @abstractmethod
    def get_camera_frame(self)->numpy.ndarray | None:
        """
        Get the current camera image.

        Returns a NumPy array of shape (480, 640, 3), dtype uint8.
        Returns None if no frame is available.

        Body: just pass
        """

    @abstractmethod
    def shutdown(self)->None:
        """
        Safely stop everything — motors off, resources released.
        Called when the program exits or on any fault.

        Body: just pass
        """
        
    @abstractmethod
    def update_display(self,mode:str,battery_v:float)->None:
        """
        Show the current mode and battery voltage on the physical display.

        Parameters:
            mode      — the mode name as a string, e.g. "NORMAL", "SAFE_PARK"
            battery_v — battery voltage as a float, e.g. 11.4

        On the real robot: writes to the OLED/LCD screen.
        In simulation: just prints a one-line status to the terminal.
        """
        pass