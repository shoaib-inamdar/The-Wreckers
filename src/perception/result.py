from dataclasses import dataclass, field
import numpy


@dataclass
class ConeDetection:
    """A single detected cone in the camera frame."""
    cx:   int    # centre x pixel
    cy:   int    # centre y pixel
    area: float  # contour area in pixels² (bigger = closer)
    side: str    # "left" or "right" (relative to image centre)


@dataclass
class PerceptionResult:
    """
    Everything the planner needs from one camera frame.
    Produced by Perception.process(), consumed by the Planner.
    """
    cones:        list[ConeDetection] = field(default_factory=list)
    gap_centre_x: int                 = 320    # default = image centre (drive straight)
    gap_width:    int                 = 0      # 0 means no gap detected
    raw_mask:     numpy.ndarray | None = field(default=None, repr=False)

    @property
    def cones_detected(self) -> bool:
        """True if at least one cone was found."""
        return len(self.cones) > 0

    @property
    def steering_error(self) -> int:
        """
        How far off-centre the gap is, in pixels.
        Negative = gap is left of centre → steer left.
        Positive = gap is right of centre → steer right.
        Zero = perfectly centred.
        Image width is 640, so centre is at x=320.
        """
        IMAGE_CENTRE_X = 320
        return self.gap_centre_x - IMAGE_CENTRE_X
