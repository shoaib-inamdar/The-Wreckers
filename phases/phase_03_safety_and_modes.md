# 🛡️ Phase 3 — Safety Layer & Mode State Machine

> **Stop after this phase and tell me "Phase 3 done!" when finished!**

---

## 🎯 Goal

Build the two things that every robot command must pass through before anything moves.

By the end of this phase:
- A `SafetyLayer` enforces speed limits, tilt limits, current limits, and a watchdog timer
- A `ModeStateMachine` controls which mode is active and forces every transition through a stopped state
- Every mode — Normal, JARVIS, Remote, Test — is defined as a state
- 8 unit tests prove the safety layer and state machine behave correctly
- **No mode can bypass safety. Ever.**

---

## 🤔 Why Safety Before Everything Else?

The safety layer is built in Phase 3 — before the planner, before the vision code, before JARVIS — because every piece of code you write from now on will pass through it. If you built the planner first and added safety later, you would be refactoring half the project.

The rule: **the safety layer is the only code allowed to tell the motors what to do.**

```
Any mode (Normal / JARVIS / Remote / Test)
            │
            │  "I want to go at speed 0.8"
            ▼
    ┌───────────────┐
    │  SafetyLayer  │  ← clips speed, checks tilt, checks watchdog
    └───────┬───────┘
            │  "Approved. Clamped to 0.7."
            ▼
    HardwareInterface.set_motor_speeds()
            │
            ▼
      SimDriver (now) / RealDriver (Phase 10)
```

If the watchdog fires, if tilt is too high, if current spikes — `SafetyLayer` stops the motors regardless of what any mode is asking for.

---

## 🧠 Three Concepts to Understand First

### 1. What Is a Watchdog Timer?

A watchdog is a countdown timer that resets every time a valid command arrives. If no command arrives within the timeout window (300 ms in this project), the watchdog fires and stops all motors.

This protects against:
- Wi-Fi drop in Remote mode → robot coasts to a stop, not into a wall
- LLM taking too long in JARVIS mode → robot stops safely
- A Python crash in the planner → motors stop immediately

```
Command arrives   Command arrives   ...silence for 300ms...
      │                 │                     │
      ▼                 ▼                     ▼
  [reset timer]    [reset timer]       [WATCHDOG FIRES]
                                       Motors → 0.0, 0.0, 0.0
```

### 2. What Is a State Machine?

A state machine is a system that can be in exactly **one state at a time** and can only move between states via defined transitions. For the Wrecking Ball:

```
              ┌─────────────────────────────────────────┐
              │              SAFE / PARK                │  ← default on boot
              │         (motors off, ready)             │
              └──┬──────────┬──────────┬──────────┬────┘
                 │          │          │          │
              switch      switch     switch    switch
                 │          │          │          │
                 ▼          ▼          ▼          ▼
            NORMAL      JARVIS     REMOTE       TEST
                 │          │          │          │
                 └──────────┴──────────┴──────────┘
                                  │
                          any fault / stop
                                  │
                                  ▼
                            SAFE / PARK
```

**Key rule:** A mode change always goes through `SAFE_PARK` first. You can never jump directly from `NORMAL` to `JARVIS`. This is a safety guarantee — the robot always passes through stopped.

### 3. What Is Clamping?

Clamping means forcing a value to stay within a range. If the planner asks for speed `1.5` and the maximum is `1.0`, the safety layer clamps it to `1.0` silently — it never crashes, it just enforces the limit.

```python
clamped = max(-limit, min(limit, requested))
```

---

## 🏗️ Folder Structure After This Phase

```
The-Wreckers/
└── src/
│   ├── safety/
│   │   ├── __init__.py        ← already exists
│   │   ├── safety_layer.py    ← NEW: SafetyLayer class
│   │   └── mode_machine.py    ← NEW: ModeStateMachine class
│   └── modes/
│       ├── __init__.py        ← already exists
│       └── mode_enum.py       ← NEW: Mode enum (SAFE_PARK, NORMAL, JARVIS, REMOTE, TEST)
└── tests/
    ├── conftest.py
    ├── test_sim_driver.py     ← already passing ✅
    ├── test_safety_layer.py   ← NEW: 5 safety tests
    └── test_mode_machine.py   ← NEW: 3 state machine tests
```

---

## 🪜 Step-by-Step Instructions

---

### Step 1 — Create `src/modes/mode_enum.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

from enum import Enum, auto

class Mode(Enum):
    """
    The five states the robot can be in.
    Only one is active at a time.
    Every transition passes through SAFE_PARK.
    """
    SAFE_PARK = auto()   # default on boot — motors off, ready
    NORMAL    = auto()   # autonomous: sees cones, drives the course
    JARVIS    = auto()   # voice + LLM: listens and interprets commands
    REMOTE    = auto()   # phone joystick: manual control
    TEST      = auto()   # calibration: spin each motor, check sensors
```

**Verify:**
```bash
uv run python -c "
from src.modes.mode_enum import Mode
print(list(Mode))
print('Default mode:', Mode.SAFE_PARK)
"
```

Expected:
```
[<Mode.SAFE_PARK: 1>, <Mode.NORMAL: 2>, <Mode.JARVIS: 3>, <Mode.REMOTE: 4>, <Mode.TEST: 5>]
Default mode: Mode.SAFE_PARK
```

---

### Step 2 — Create `src/safety/safety_layer.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

import time
from src.hal.interface import HardwareInterface

# ── Limits (tune these when real hardware arrives) ──────────────────────────
MAX_SPEED        = 1.0    # absolute max motor command, -1.0 to +1.0
JARVIS_MAX_SPEED = 0.6    # JARVIS mode is capped lower for extra safety
MAX_TILT_DEG     = 45.0   # if body tilts more than this, emergency stop
WATCHDOG_MS      = 300    # milliseconds of silence before motors stop


class SafetyLayer:
    """
    The only code allowed to call set_motor_speeds() on the HAL.
    Every motor command from every mode must pass through here.
    """

    def __init__(self, hal: HardwareInterface):
        store hal as self.hal
        self.last_command_time = time.monotonic()   # for the watchdog
        self.emergency_stopped = False              # latched fault flag
        print("[SAFETY] SafetyLayer ready.")

    # ── Public API ───────────────────────────────────────────────────────────

    def send_speeds(
        self,
        left: float,
        right: float,
        back: float,
        jarvis_mode: bool = False,
    ) -> bool:
        """
        Validate and forward motor speeds to the HAL.
        Returns True if the command was sent, False if it was blocked.

        Steps:
        1. If self.emergency_stopped is True:
               print a warning and return False immediately
               # a latched fault can only be cleared by reset()

        2. Check the watchdog:
               call self._check_watchdog()
               if it returns False: return False
               # watchdog fires if too much time passed since last command

        3. Clamp each speed to the allowed range:
               limit = JARVIS_MAX_SPEED if jarvis_mode else MAX_SPEED
               left  = clamp(left,  -limit, +limit)
               right = clamp(right, -limit, +limit)
               back  = clamp(back,  -limit, +limit)

        4. Check tilt from the IMU:
               call self._check_tilt()
               if it returns False: return False

        5. Update the watchdog timestamp:
               self.last_command_time = time.monotonic()

        6. Send to HAL:
               self.hal.set_motor_speeds(left, right, back)
               return True
        """

    def emergency_stop(self) -> None:
        """
        Immediately stop all motors and latch the fault.
        The robot will not move again until reset() is called.

        Steps:
        1. self.hal.set_motor_speeds(0.0, 0.0, 0.0)
        2. self.emergency_stopped = True
        3. print("[SAFETY] ⚠️  EMERGENCY STOP — motors zeroed, fault latched.")
        """

    def reset(self) -> None:
        """
        Clear the latched emergency stop so normal operation can resume.
        Only call this after the fault has been investigated.

        Steps:
        1. self.emergency_stopped = False
        2. self.last_command_time = time.monotonic()
        3. print("[SAFETY] Fault cleared — ready to resume.")
        """

    def tick(self) -> None:
        """
        Call this regularly (e.g. every 50 ms) to let the watchdog fire
        if no commands have arrived.

        Steps:
        1. self._check_watchdog()
        """

    # ── Private helpers ──────────────────────────────────────────────────────

    def _check_watchdog(self) -> bool:
        """
        Returns True if commands are arriving on time.
        Returns False (and stops motors) if too much time has passed.

        Steps:
        1. elapsed_ms = (time.monotonic() - self.last_command_time) * 1000
        2. If elapsed_ms > WATCHDOG_MS:
               self.hal.set_motor_speeds(0.0, 0.0, 0.0)
               print(f"[SAFETY] Watchdog fired after {elapsed_ms:.0f} ms — motors stopped.")
               return False
        3. return True
        """

    def _check_tilt(self) -> bool:
        """
        Returns True if the body tilt is within the safe limit.
        Returns False (and triggers emergency stop) if tilt is too high.

        Steps:
        1. imu = self.hal.read_imu()
        2. tilt = max(abs(imu["roll"]), abs(imu["pitch"]))
        3. If tilt > MAX_TILT_DEG:
               self.emergency_stop()
               print(f"[SAFETY] Tilt limit exceeded ({tilt:.1f}°) — emergency stop.")
               return False
        4. return True
        """
```

> ⚠️ **Watch out:** `_check_watchdog` must use `time.monotonic()`, not `time.time()`. `monotonic()` never goes backwards (e.g. when the system clock syncs) — `time()` can, which would fake a watchdog timeout or miss one.

**Verify it loads:**
```bash
uv run python -c "
from src.drivers.sim_driver import SimDriver
from src.safety.safety_layer import SafetyLayer
hal = SimDriver()
safety = SafetyLayer(hal)
result = safety.send_speeds(0.5, 0.3, 0.0)
print('Command accepted:', result)
"
```

Expected:
```
[SIM] SimDriver ready — no real hardware connected.
[SAFETY] SafetyLayer ready.
[SIM] Motors → left=0.50  right=0.30  back=0.00
Command accepted: True
```

---

### Step 3 — Create `src/safety/mode_machine.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

from src.modes.mode_enum import Mode
from src.safety.safety_layer import SafetyLayer

# Which modes can the user switch to from SAFE_PARK?
ALLOWED_FROM_SAFE_PARK = {Mode.NORMAL, Mode.JARVIS, Mode.REMOTE, Mode.TEST}

# Competition lock — if True, only NORMAL and TEST are allowed
COMPETITION_LOCK = False   # set to True in config before a competition run


class ModeStateMachine:
    """
    Controls which mode is active.
    Enforces: every transition passes through SAFE_PARK.
    """

    def __init__(self, safety: SafetyLayer):
        self.safety  = safety
        self.current = Mode.SAFE_PARK      # always start here
        print(f"[MODE] State machine ready. Mode: {self.current.name}")

    def request_mode(self, target: Mode) -> bool:
        """
        Ask to switch to a new mode.
        Returns True if the switch happened, False if it was refused.

        Rules:
        - If already in target mode: return True (no-op)
        - If in SAFE_PARK: allow any mode in ALLOWED_FROM_SAFE_PARK
              (unless COMPETITION_LOCK blocks JARVIS and REMOTE)
        - If in any other mode: refuse — caller must go to SAFE_PARK first

        Steps:
        1. If self.current == target:
               return True

        2. If self.current != Mode.SAFE_PARK:
               print(f"[MODE] Refused: must return to SAFE_PARK before switching to {target.name}")
               return False

        3. If COMPETITION_LOCK and target in {Mode.JARVIS, Mode.REMOTE}:
               print("[MODE] Refused: competition lock is active.")
               return False

        4. If target not in ALLOWED_FROM_SAFE_PARK:
               print(f"[MODE] Refused: {target.name} is not a valid mode.")
               return False

        5. self.current = target
           print(f"[MODE] Switched to {target.name}")
           return True
        """

    def return_to_safe(self) -> None:
        """
        Immediately go back to SAFE_PARK and stop motors.
        Called on any fault, lost connection, or user stop command.

        Steps:
        1. self.safety.emergency_stop()   ← motors off immediately
        2. self.safety.reset()            ← clear the latch so we can move again later
        3. self.current = Mode.SAFE_PARK
        4. print("[MODE] Returned to SAFE_PARK.")
        """

    @property
    def mode(self) -> Mode:
        """Return the current active mode."""
        return self.current
```

**Verify:**
```bash
uv run python -c "
from src.drivers.sim_driver import SimDriver
from src.safety.safety_layer import SafetyLayer
from src.safety.mode_machine import ModeStateMachine
from src.modes.mode_enum import Mode

hal    = SimDriver()
safety = SafetyLayer(hal)
fsm    = ModeStateMachine(safety)

print('Start:', fsm.mode)
print('Switch to NORMAL:', fsm.request_mode(Mode.NORMAL))
print('Current:', fsm.mode)
print('Switch to JARVIS (must fail):', fsm.request_mode(Mode.JARVIS))
fsm.return_to_safe()
print('After return_to_safe:', fsm.mode)
"
```

Expected:
```
[MODE] State machine ready. Mode: SAFE_PARK
Start: Mode.SAFE_PARK
[MODE] Switched to NORMAL
Switch to NORMAL: True
Current: Mode.NORMAL
[MODE] Refused: must return to SAFE_PARK before switching to JARVIS
Switch to JARVIS (must fail): False
[SAFETY] ⚠️  EMERGENCY STOP — motors zeroed, fault latched.
[SAFETY] Fault cleared — ready to resume.
[MODE] Returned to SAFE_PARK.
After return_to_safe: Mode.SAFE_PARK
```

---

### Step 4 — Write `tests/test_safety_layer.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

import time
import pytest
from src.drivers.sim_driver import SimDriver
from src.safety.safety_layer import SafetyLayer, WATCHDOG_MS, MAX_SPEED, JARVIS_MAX_SPEED


def test_send_speeds_accepted_within_limits():
    """Normal speeds within range must be accepted and reach the HAL."""
    hal    = SimDriver()
    safety = SafetyLayer(hal)

    result = safety.send_speeds(0.5, -0.3, 0.0)

    assert result is True
    assert hal.last_speeds == (0.5, -0.3, 0.0)


def test_send_speeds_clamped_to_max():
    """Speeds over the limit must be clamped, not rejected."""
    hal    = SimDriver()
    safety = SafetyLayer(hal)

    safety.send_speeds(1.5, -2.0, 0.8)   # 1.5 and 2.0 exceed MAX_SPEED

    left, right, back = hal.last_speeds
    assert left  <= MAX_SPEED
    assert right >= -MAX_SPEED   # negative direction, still clamped
    assert back  <= MAX_SPEED


def test_jarvis_mode_uses_lower_speed_cap():
    """In JARVIS mode, speeds must be capped at JARVIS_MAX_SPEED, not MAX_SPEED."""
    hal    = SimDriver()
    safety = SafetyLayer(hal)

    safety.send_speeds(1.0, 1.0, 1.0, jarvis_mode=True)

    left, right, back = hal.last_speeds
    assert left  <= JARVIS_MAX_SPEED
    assert right <= JARVIS_MAX_SPEED
    assert back  <= JARVIS_MAX_SPEED


def test_emergency_stop_zeroes_motors_and_latches():
    """After emergency_stop(), motors must be zero and further commands must be blocked."""
    hal    = SimDriver()
    safety = SafetyLayer(hal)

    safety.send_speeds(0.5, 0.5, 0.5)
    safety.emergency_stop()

    # Motors must be zero
    assert hal.last_speeds == (0.0, 0.0, 0.0)

    # Further commands must be blocked while latched
    result = safety.send_speeds(0.5, 0.5, 0.5)
    assert result is False
    assert hal.last_speeds == (0.0, 0.0, 0.0)   # still zero


def test_reset_clears_latch_and_allows_commands():
    """After reset(), commands must be accepted again."""
    hal    = SimDriver()
    safety = SafetyLayer(hal)

    safety.emergency_stop()
    safety.reset()

    result = safety.send_speeds(0.3, 0.3, 0.3)
    assert result is True
```

---

### Step 5 — Write `tests/test_mode_machine.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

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
    assert fsm.mode == Mode.NORMAL   # still in NORMAL, not REMOTE
```

---

### Step 6 — Run All Tests

```bash
uv run pytest tests/ -v
```

**What you should see:**

```
tests/test_sim_driver.py::test_set_motor_speeds_stores_values       PASSED ✅
tests/test_sim_driver.py::test_read_imu_returns_correct_structure   PASSED ✅
tests/test_sim_driver.py::test_get_camera_frame_correct_shape       PASSED ✅
tests/test_sim_driver.py::test_shutdown_zeros_all_motors            PASSED ✅
tests/test_safety_layer.py::test_send_speeds_accepted_within_limits PASSED ✅
tests/test_safety_layer.py::test_send_speeds_clamped_to_max         PASSED ✅
tests/test_safety_layer.py::test_jarvis_mode_uses_lower_speed_cap   PASSED ✅
tests/test_safety_layer.py::test_emergency_stop_zeroes_and_latches  PASSED ✅
tests/test_safety_layer.py::test_reset_clears_latch                 PASSED ✅
tests/test_mode_machine.py::test_starts_in_safe_park               PASSED ✅
tests/test_mode_machine.py::test_switch_from_safe_park_to_normal    PASSED ✅
tests/test_mode_machine.py::test_cannot_jump_between_active_modes   PASSED ✅

12 passed in 0.XXs
```

12 green. 🟢

---

### Step 7 — Commit

```bash
git add .
git status        # double-check .env is NOT listed
git commit -m "Phase 3: SafetyLayer and ModeStateMachine with 12 passing tests"
```

---

## 📁 New Files in Phase 3

| File | Purpose |
|------|---------|
| `src/modes/mode_enum.py` | `Mode` enum — the 5 robot states |
| `src/safety/safety_layer.py` | `SafetyLayer` — speed clamp, watchdog, tilt check, emergency stop |
| `src/safety/mode_machine.py` | `ModeStateMachine` — enforces legal mode transitions |
| `tests/test_safety_layer.py` | 5 tests for `SafetyLayer` |
| `tests/test_mode_machine.py` | 3 tests for `ModeStateMachine` |

---

## ⚠️ Common Mistakes

| Mistake | Fix |
|---------|-----|
| Using `time.time()` in watchdog instead of `time.monotonic()` | `time()` can jump backwards on clock sync — always use `monotonic()` for elapsed time |
| Forgetting to reset `last_command_time` in `reset()` | The watchdog will fire immediately after reset — always reset the timestamp too |
| Allowing mode jumps without going through SAFE_PARK | The whole safety contract breaks — `request_mode()` must check `self.current != SAFE_PARK` |
| Calling `hal.set_motor_speeds()` directly from mode code | Only `SafetyLayer` is allowed to touch motors — this rule must never be broken |
| Making `emergency_stopped` a local variable | It must be `self.emergency_stopped` so it persists across calls and latches correctly |

---

## ✅ Phase 3 Success Checklist

- [ ] 🟢 `uv run pytest tests/ -v` → **12 passed** in green
- [ ] 🟢 Manual verify: `request_mode(NORMAL)` from SAFE_PARK succeeds
- [ ] 🟢 Manual verify: `request_mode(REMOTE)` while in NORMAL is refused
- [ ] 🟢 Manual verify: `emergency_stop()` zeros motors and blocks further commands
- [ ] 🟢 `git log` shows 3 commits — skeleton, HAL, safety + modes

---

## 🎊 What You Have After Phase 3

The robot now has a **complete safety backbone**.

- 🛡️ Every motor command is validated before it reaches hardware
- ⏱️ A watchdog that stops the robot if commands go silent for 300 ms
- 🔀 A state machine that guarantees safe mode transitions
- 🔒 A competition lock ready to disable JARVIS and Remote on race day
- 🟢 12 passing tests — the safety layer is proven, not hoped

No future phase can break this. Any code that tries to bypass `SafetyLayer` will be a clear violation of the architecture you just built.

---

## 🎉 When Done

Tell me **"Phase 3 done!"** and we move to **Phase 4 — Perception: Cone Detection** 👁️

In Phase 4 you will:
- Write the `Perception` module that reads camera frames from the HAL
- Detect orange cones using OpenCV colour thresholds
- Estimate the gap centre between left and right cone pairs
- Test it on the black dummy frame and on a real cone photo

The robot will see for the first time — in simulation. 🏁

---

*Phase 3 — Safety Layer & Mode State Machine*

