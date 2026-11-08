from src.modes.mode_enum import Mode
from src.safety.safety_layer import SafetyLayer

ALLOWED_FROM_SAFE_PARK = (Mode.NORMAL, Mode.JARVIS, Mode.REMOTE, Mode.TEST)

COMPETITION_LOCK=False

class ModeStateMachine:
    """
    Controls which mode is active.
    Enforces: every transition passes through SAFE_PARK.
    """

    def __init__(self,safety:SafetyLayer):
        self.safety=safety
        self.current=Mode.SAFE_PARK
        print(f"[MODE] State machine ready. Mode: {self.current.name}")

    def request_mode(self,target:Mode)->bool:
        """Ask to switch to a new mode.
        Returns True if the switch happened, False if it was refused."""

        if self.current == target:
            return True

        if self.current!=Mode.SAFE_PARK:
            print(f"[MODE] Refused: must return to SAFE_PARK before switching to {target.name}")

            return False

        if COMPETITION_LOCK and target in(Mode.JARVIS,Mode.REMOTE):
            print("[MODE] Refused: competition lock is active.")
            return False

        if target not in ALLOWED_FROM_SAFE_PARK:
            print(f"[MODE] Refused: {target.name} is not a valid mode.")
            return False
        
        self.current=target
        print(f"[MODE] Switched to {target.name}")
        return True

    def return_to_safe(self)->None:
        """Immediately go back to SAFE_PARK and stop motors.
        Called on any fault, lost connection, or user stop command."""

        self.safety.emergency_stop()
        self.safety.reset()
        self.current=Mode.SAFE_PARK
        print("[MODE] Returned to SAFE_PARK.")

    @property
    def mode(self)->Mode:
        """Return the current active mode."""
        return self.current

        