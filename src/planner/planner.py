from src.perception.result import PerceptionResult

# How aggressively to steer toward the gap centre.
# 1.0 = one pixel of error = 1/320 of full steering.
STEER_GAIN = 1.0 / 320.0

NORMAL_SPEED   = 0.5    # forward speed fraction when cones are visible
CAUTIOUS_SPEED = 0.25   # slower when gap is narrow or no cones visible
NARROW_GAP_PX  = 100    # gap width (pixels) below which we slow down


class Planner:
    """
    Reads a PerceptionResult and decides the robot's next move.
    Outputs (vy, steer) — both in -1.0 to +1.0 range.
    The Controller turns these into wheel speeds.
    """

    def plan(self, result: PerceptionResult) -> tuple[float, float]:
        """
        Decide forward speed and steering from perception.
        Returns (vy, steer):
            vy    — forward speed fraction, 0.0 = stopped, +1.0 = full ahead
            steer — steering fraction, -1.0 = full left, +1.0 = full right
        """
        if not result.cones_detected:
            # No cones visible — drive slowly straight and hope to find them
            return (CAUTIOUS_SPEED, 0.0)

        # steering_error: +ve = gap is right → steer right (+steer)
        steer = result.steering_error * STEER_GAIN
        steer = max(-1.0, min(1.0, steer))

        vy = CAUTIOUS_SPEED if result.gap_width < NARROW_GAP_PX else NORMAL_SPEED

        return (vy, steer)
