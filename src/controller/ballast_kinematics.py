
import math

from config.settings import (
    SHELL_RADIUS_M,
    BALLAST_TRAVEL_M,
    BALLAST_MASS_KG,
    TOTAL_MASS_KG,
    COG_DEPTH_M,
)


class BallastKinematics:
    """
     Maps a normalised steering demand to a ballast position and
    predicts the resulting yaw rate.

    The steering demand (steer) is -1.0 to +1.0.
    It maps linearly to the ballast position in [-1, +1].

    Physics (Ren et al. 2023, design doc §9):
        s     = steer × BALLAST_TRAVEL_M
        Δ_cog = BALLAST_MASS_KG × s / TOTAL_MASS_KG
        φ     = atan(Δ_cog / COG_DEPTH_M)      lean angle (rad)
        ω     = v × tan(φ) / R                  yaw rate (rad/s)
    """

    def steer_to_ballast(self, steer: float) -> float:
        """
        Convert normalised steering demand to normalised ballast position.
        steer: -1.0 (full left) to +1.0 (full right)
        Returns ballast position in the same range.
        """
        return max(-1.0, min(1.0, steer))

    def lean_angle_rad(self, ballast_norm: float) -> float:
        """Return the lean angle in radians for a given normalised ballast position."""

        ballast_norm = max(-1.0, min(1.0, ballast_norm))

        s = ballast_norm * BALLAST_TRAVEL_M

        delta = (
            BALLAST_MASS_KG * s
            / TOTAL_MASS_KG
        )

        return math.atan2(delta, COG_DEPTH_M)

    def yaw_rate(self, speed_ms: float, ballast_norm: float) -> float:
        """
        Return the predicted yaw rate in rad/s.
        Positive = turning right (clockwise from above).
        """

        phi = self.lean_angle_rad(ballast_norm)

        return (
            speed_ms * math.tan(phi)
            / SHELL_RADIUS_M
        )

    def turn_radius(self, ballast_norm: float) -> float:
        """
        Return the turning radius in metres for a given ballast position.
        Returns float('inf') if ballast is centred (driving straight)..
        """
        phi = self.lean_angle_rad(ballast_norm)

        if abs(phi) < 1e-6:
            return float("inf")

        return SHELL_RADIUS_M / math.tan(phi)
