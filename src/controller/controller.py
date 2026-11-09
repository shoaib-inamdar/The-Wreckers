from src.hal.interface import HardwareInterface
from src.safety.safety_layer import SafetyLayer
from src.controller.kinematics import Kinematics
from config.settings import MAX_SPEED_MS,MAX_TURN_RATE_RPS

class Controller:
    """
    Takes a desired heading and speed from the Planner,
    applies IMU tilt correction, runs inverse kinematics,
    and sends the result through SafetyLayer to the HAL.
    """
    def __init__(self,hal:HardwareInterface,safety:SafetyLayer):
        self.hal=hal
        self.safety=safety
        self.kin=Kinematics()
    
    def drive(
        self,
        vy:float, # forward speed, -1.0 to +1.0 (fraction of MAX_SPEED_MS)
        steer:float, # steering demand, -1.0 (full left) to +1.0 (full right)
        jarvis_mode:bool=False
    )->bool:

        """
        Convert a high-level drive command into three wheel speeds.
        Returns True if the command reached the motors, False if blocked by safety.
        """
        vy_ms=vy* MAX_SPEED_MS 
        omega_z=-steer * MAX_TURN_RATE_RPS # rad/s (negative = steer right = CW)
                            # Why negative? steer > 0 means "gap is to the right, turn right"
               # Turning right = clockwise = negative ωz in our frame.

        imu=self.hal.read_imu()

        # If the body is tilted forward (pitch > 0), the camera sees the ground.
        # Reduce forward speed proportionally to prevent overcorrection.
        tilt_factor=max(0.0,1.0-abs(imu["pitch"])/45.0)
        vy_ms=vy_ms*tilt_factor

        w_B,w_L,w_R=self.kin.compute(0.0,vy_ms,omega_z)
        n_B,n_L,n_R=self.kin.normalise(w_B,w_L,w_R)

        return self.safety.send_speeds(n_B,n_L,n_R,jarvis_mode=jarvis_mode)

    def stop(self) -> None:
        """Stop all motors immediately."""
        self.safety.send_speeds(0.0, 0.0, 0.0)