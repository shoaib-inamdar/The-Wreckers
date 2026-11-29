
"""
SteeringSmoother — rate-limits ballast steering commands.

The physical ballast takes ~0.5 s to traverse its full range.
Sending step changes saturates the actuator and causes overshoot.
This class limits the steer signal to MAX_RATE normalized units/second.
"""


class SteeringSmoother:
    """
    Rate-limiting low-pass filter for ballast position commands.

    Attributes
    ----------
    MAX_RATE : float
        Maximum change in normalised steer per second (0.0 – 1.0 scale).
    """

    MAX_RATE: float = 0.5

    def __init__(self, dt: float = 0.05) -> None:
        """ Parameters
        ----------
        dt : float
            Control-loop timestep in seconds (default 50 ms → 20 Hz)."""
        if dt <= 0:
            raise ValueError("dt must be greater than zero")

        self._pos: float = 0.0
        self._dt: float = dt

    def update(self, target: float) -> float:
        """Step the smoother toward *target* by at most MAX_RATE * dt.

        Parameters
        ----------
        target : float
            Desired steer in [-1.0, +1.0].

        Returns
        -------
        float
            New smoothed steer position, clamped to [-1.0, +1.0]."""
        
        target = max(-1.0, min(1.0, float(target)))
        max_step = self.MAX_RATE * self._dt
        error = target - self._pos

        step = max(-max_step, min(max_step, error))
        self._pos += step

        
        self._pos = max(-1.0, min(1.0, self._pos))

        return self._pos

    def reset(self) -> None:
        """Reset smoothed position to zero (e.g., between runs)."""
        self._pos = 0.0

    @property
    def position(self) -> float:
        """Read current smoothed steer position without updating."""
        return self._pos
