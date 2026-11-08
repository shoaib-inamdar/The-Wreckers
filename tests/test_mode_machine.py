from src.drivers.sim_driver import SimDriver
from src.safety.safety_layer import SafetyLayer
from src.safety.mode_machine import ModeStateMachine
from src.modes.mode_enum import Mode


def _make_fsm():
    """Helper: build a fresh FSM wired to a SimDriver."""
    hal    = SimDriver()
    safety = SafetyLayer(hal)
    return ModeStateMachine(safety), hal


def test_starts_in_safe_park():
    """The state machine must boot in SAFE_PARK."""
    fsm, _ = _make_fsm()
    assert fsm.mode == Mode.SAFE_PARK


def test_switch_from_safe_park_to_normal():
    """Switching to NORMAL from SAFE_PARK must succeed."""
    fsm, _ = _make_fsm()
    result  = fsm.request_mode(Mode.NORMAL)
    assert result is True
    assert fsm.mode == Mode.NORMAL


def test_cannot_jump_between_active_modes():
    """Must return to SAFE_PARK before switching to a different active mode."""
    fsm, _ = _make_fsm()

    fsm.request_mode(Mode.NORMAL)
    result = fsm.request_mode(Mode.REMOTE)   # must be refused

    assert result is False
    assert fsm.mode == Mode.NORMAL

