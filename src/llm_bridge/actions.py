from dataclasses import dataclass
from typing import Callable


@dataclass
class Action:
    name: str
    description: str
    func: Callable[..., str]
    params: list[str]


ACTIONS: dict[str, Action] = {}


def build_action_registry(controller, safety, mode_fsm) -> None:
    """
    Register all allowed JARVIS actions.
    Call this once after the hardware stack is ready.
    """
    global ACTIONS

    def _drive_forward(speed: float = 0.4) -> str:
        speed = max(0.0, min(0.6, float(speed)))
        controller.drive(vy=speed, steer=0.0, jarvis_mode=True)
        return f"Moving forward at {int(speed * 100)}% speed."

    def _drive_backward(speed: float = 0.3) -> str:
        speed = max(0.0, min(0.6, float(speed)))
        controller.drive(vy=-speed, steer=0.0, jarvis_mode=True)   # BUG FIX: was vy=0,steer=speed (wrong!)
        return f"Moving backward at {int(speed * 100)}% speed."    # BUG FIX: return said "Turning left"

    def _turn_left(speed: float = 0.4) -> str:
        speed = max(0.0, min(0.6, float(speed)))
        controller.drive(vy=0.0, steer=-speed, jarvis_mode=True)
        return f"Turning left at {int(speed * 100)}%."

    def _turn_right(speed: float = 0.4) -> str:
        speed = max(0.0, min(0.6, float(speed)))
        controller.drive(vy=0.0, steer=speed, jarvis_mode=True)
        return f"Turning right at {int(speed * 100)}%."

    def _stop() -> str:
        safety.emergency_stop()   # BUG FIX: was "emerygency_stop" (typo)
        safety.reset()
        return "Stopped. All motors off."

    def _set_mode(mode_name: str = "NORMAL") -> str:
        from src.modes.mode_enum import Mode
        try:
            target = Mode[mode_name.upper()]
        except KeyError:
            return f"Unknown mode '{mode_name}'."
        ok = mode_fsm.request_mode(target)
        return f"Mode set to {target.name}." if ok else f"Cannot switch to {target.name} right now."

    ACTIONS = {
        "drive_forward":  Action("drive_forward",  "Drive the robot forward. Optional: speed 0.1-0.6.", _drive_forward, ["speed"]),
        "drive_backward": Action("drive_backward", "Drive the robot backward. Optional: speed 0.1-0.6.", _drive_backward, ["speed"]),
        "turn_left":      Action("turn_left",      "Rotate the robot left (counter-clockwise). Optional: speed.", _turn_left, ["speed"]),
        "turn_right":     Action("turn_right",     "Rotate the robot right (clockwise). Optional: speed.", _turn_right, ["speed"]),
        "stop":           Action("stop",           "Stop all motors immediately. Use for any stop/halt/freeze request.", _stop, []),
        "set_mode":       Action("set_mode",       "Change operating mode. mode_name: NORMAL, SAFE_PARK, TEST.", _set_mode, ["mode_name"]),
    }


def execute_action(action_name: str, params: dict) -> str:
    """
    Look up and call an action by name.
    Returns a plain-English result string (spoken by TTS).
    """
    action = ACTIONS.get(action_name)
    if action is None:
        return f"I don't know how to do '{action_name}'."
    try:
        safe_params = {k: v for k, v in params.items() if k in action.params}
        return action.func(**safe_params)
    except Exception as exc:
        return f"Action failed: {exc}"
