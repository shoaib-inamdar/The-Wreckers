from dataclasses import dataclass, field
import numpy


@dataclass
class ConeDetection:
    
    side:   str    # "left" (yellow) or "right" (red)
    x:      int    # pixel x of cone centre
    y:      int    # pixel y of cone centre
    radius: int    # pixel radius of enclosing circle
    color:  str    # "red" or "yellow"


@dataclass
class PerceptionResult:
    """
    Everything the planner needs from one camera frame.
    Produced by Perception.process(), consumed by the Planner.
    """
    cones:       list[ConeDetection]
    image_width: int = 640

    @property
    def cones_detected(self) -> bool:
        """True if at least one cone was found."""
        return len(self.cones) > 0

    @property
    def red_cones(self) -> list[ConeDetection]:
        return [c for c in self.cones if c.color == "red"]

    @property
    def yellow_cones(self) -> list[ConeDetection]:
        return [c for c in self.cones if c.color == "yellow"]

    @property
    def steering_error(self) -> int:
        """
        Pixels from image centre to gap centre.
        Positive = gap is to the right → steer right.
        """
        IMAGE_CENTRE_X = 320
        return self.gap_centre_x - IMAGE_CENTRE_X

        centre = self.image_width / 2.0
        red    = self.red_cones
        yellow = self.yellow_cones

        if red and yellow:
            gap_centre = (red[0].x + yellow[0].x) / 2.0
            return gap_centre - centre

        if red:
            return red[0].x - 100 - centre   # steer left of red cone

        if yellow:
            return yellow[0].x + 100 - centre  # steer right of yellow cone

        return 0.0

    @property
    def gap_width(self) -> float:
        """Pixel width of the gap between nearest red and yellow cone."""
        red    = self.red_cones
        yellow = self.yellow_cones
        if red and yellow:
            return float(abs(red[0].x - yellow[0].x))
        return 999.0   # no boundaries visible — treat as wide open