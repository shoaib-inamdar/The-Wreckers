from enum import Enum, auto

class Mode(Enum):
    """
    The five states the robot can be in.
    Only one is active at a time.
    Every transition passes through SAFE_PARK.
    """

    SAFE_PARK=auto()
    NORMAL=auto()
    JARVIS=auto()
    REMOTE=auto()
    TEST=auto()

    