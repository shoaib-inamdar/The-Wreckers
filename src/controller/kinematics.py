import math
import numpy
from config.settings import WHEEL_ANGLES_RAD,WHEEL_RADIUS_M, FRAME_RADIUS_M

class Kinematics:
    """
    3-wheel inverse kinematics for the Wrecking Ball spherical robot.

    Takes a desired robot velocity (vx, vy, ωz) and returns the
    normalised speed command for each wheel (-1.0 to +1.0).

    Coordinate frame (looking down from above):
        +x = right
        +y = forward
        +ωz = counter-clockwise rotation
    """

    def __init__(self,wheel_radius:float=WHEEL_RADIUS_M,frame_radius:float=FRAME_RADIUS_M):
        self.r=wheel_radius
        self.L=frame_radius

        # Build the 3×3 kinematics matrix M once at init time.
        # Row i = [-sin(θ_i), cos(θ_i), L] / r
        # Multiplying M × [vx, vy, ωz]^T gives [ω_B, ω_L, ω_R].

        rows=[]
        for key in ("B","L","R"):
            theta=WHEEL_ANGLES_RAD[key]
            row=[
                -math.sin(theta)/self.r,
                math.cos(theta)/self.r,
                self.L/ self.r,
            ]
            rows.append(row)

        self._M=numpy.array(rows)

    def compute(self,vx:float,vy:float,omega_z:float)->tuple[float,float,float]:
        """
        Compute wheel speeds for a desired body velocity.

        Parameters:
            vx      — lateral speed  m/s  (+x = right)
            vy      — forward speed  m/s  (+y = forward)
            omega_z — rotation rate  rad/s (+ωz = CCW)

        Returns:
            (w_B, w_L, w_R) — wheel angular velocities in rad/s
        """

        v_vec=numpy.array([vx,vy,omega_z])

        w_vec=self._M @ v_vec

        return float(w_vec[0]),float(w_vec[1]),float(w_vec[2])

    def normalise(self,w_B:float,w_L:float,w_R:float,max_wheel_speed_rps:float=31.4)->tuple[float,float,float]: # 300 rpm → rad/s = 300 × 2π/60
        """
        Normalise wheel speeds to the range -1.0 to +1.0.

        The motor driver accepts -1.0 to +1.0 (percentage of max speed).
        This function scales ALL three speeds proportionally so the fastest
        wheel is at ±1.0 and the others keep their relative ratio.
        """

        speeds=[w_B,w_L,w_R]
        peak=max(abs(s) for s in speeds)
        if peak==0.0 or peak <= max_wheel_speed_rps:
            return tuple(s/max_wheel_speed_rps for s in speeds)
        else:
            return tuple(s/peak for s in speeds)
