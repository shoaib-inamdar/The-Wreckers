from abc import ABC, abstractmethod
import numpy

class HardwareInterface(ABC):
    """
    The contract every hardware driver must follow.
    The robot brain only ever calls these four methods.
    It never knows whether SimDriver or RealDriver is behind them.
    """

    @abstractmethod
    def set_motor_speeds(self,left:float,right:float,back:float)->None:
        """
        Set the speed of the three omni-wheel motors.

        Each value is a float from -1.0 to +1.0:
            0.0  → stopped
           +1.0  → full speed forward
           -1.0  → full speed reverse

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
        
