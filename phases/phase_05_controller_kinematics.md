# 🧭 Phase 5 — Controller: 3-Wheel Kinematics & Planner

> **Stop after this phase and tell me "Phase 5 done!" when finished!**

---

## 🎯 Goal

Give the robot brain the ability to translate "go forward at 0.5 m/s" into actual speeds for each of the three omni wheels — using real physics.

By the end of this phase:
- A `Kinematics` class computes the 3-wheel inverse kinematics (the maths that converts direction + speed into 3 wheel speeds)
- A `Controller` holds the kinematics and applies IMU tilt correction
- A `Planner` reads `PerceptionResult` from perception and outputs a heading + speed
- The display HAL method is added (`update_display`) — the groundwork for the physical display
- 6 new tests pass — total 23 green

---

## 🤔 What Is the Controller?

```
PerceptionResult (gap_centre_x, steering_error)
            │
            ▼
        [Planner]
      "turn left, speed 0.4 m/s"
            │  (vx, vy, ωz)
            ▼
        [Controller]
      IMU tilt correction applied
            │  (vx', vy', ωz')
            ▼
        [Kinematics]
      inverse kinematics matrix
            │  (ω_B, ω_L, ω_R)  — wheel speeds -1.0 to +1.0
            ▼
        [SafetyLayer]
      clamped and validated
            │
            ▼
        HAL.set_motor_speeds(B, L, R)
```

---

## 🧠 The Maths — 3-Wheel Inverse Kinematics

Your three wheels are on a triangular frame, 120° apart:

```
         [B] ← back wheel  (θ = 90°)
          │
   [L]───[C]───[R]
  θ=210°        θ=330°
```

For any desired robot velocity `(vx, vy, ωz)`, the speed needed from wheel `i` is:

```
ω_i = ( -vx·sin(θ_i) + vy·cos(θ_i) + L·ωz ) / r_wheel
```

Where:
- `θ_B = 90°`, `θ_L = 210°`, `θ_R = 330°`
- `L` = distance from frame centre to wheel contact on shell (measure your frame!)
- `r_wheel` = wheel roller radius at contact point (≈ 0.05 m for 100 mm wheel)

This gives you a **3×3 kinematics matrix** you can multiply by `[vx, vy, ωz]` to get `[ω_B, ω_L, ω_R]`.

| Motion | ω_B | ω_L | ω_R |
|--------|-----|-----|-----|
| Forward (vy=+1) | 0 | +0.87 | -0.87 |
| Rotate CW (ωz=+1) | +1 | +1 | +1 |
| Left strafe (vx=-1) | -1 | +0.5 | +0.5 |

---

## 🏗️ Folder Structure After This Phase

```
The-Wreckers/
├── config/
│   └── settings.py              ← NEW: ARM_ANGLE_DEG, WHEEL_RADIUS_M, FRAME_RADIUS_M
├── src/
│   ├── hal/
│   │   └── interface.py         ← UPDATED: add update_display() abstract method
│   ├── drivers/
│   │   ├── sim_driver.py        ← UPDATED: add fake update_display()
│   │   └── real_driver.py       ← UPDATED: add update_display() stub
│   ├── controller/
│   │   ├── __init__.py          ← already exists
│   │   ├── kinematics.py        ← NEW: 3-wheel inverse kinematics
│   │   └── controller.py        ← NEW: Controller class with IMU tilt correction
│   └── planner/
│       ├── __init__.py          ← already exists
│       └── planner.py           ← NEW: Planner class
└── tests/
    ├── test_kinematics.py        ← NEW: 4 kinematics tests
    └── test_planner.py           ← NEW: 2 planner tests
```

---

## 🪜 Step-by-Step Instructions

---

### Step 1 — Create `config/settings.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

import math

# ── Wheel geometry ───────────────────────────────────────────────────────────
# Measure these from your real frame before Phase 10.
# Until then, use these estimates — the simulator uses them too.

ARM_ANGLE_DEG  = 35.26    # degrees from bottom of sphere to wheel contact
                           # 35.26° is the optimal 3-orthogonal angle from the literature
                           # Measure the real angle from your frame and update this.

WHEEL_RADIUS_M = 0.05     # metres — radius of the omni wheel at the roller contact
                           # Your wheel is 100 mm diameter → radius = 0.05 m

FRAME_RADIUS_M = 0.165    # metres — distance from frame centre to wheel contact on shell
                           # Measure: from centre of triangular frame to centre of wheel hub
                           # This is L in the kinematics formula.

SPHERE_RADIUS_M = 0.350   # metres — 700 mm sphere → 350 mm radius

# ── Wheel angles (do not change — fixed by the triangular layout) ────────────
WHEEL_ANGLES_DEG = {
    "B": 90.0,    # back wheel
    "L": 210.0,   # front-left wheel
    "R": 330.0,   # front-right wheel
}

# Precompute sin/cos for each wheel angle (used in kinematics matrix)
WHEEL_ANGLES_RAD = {k: math.radians(v) for k, v in WHEEL_ANGLES_DEG.items()}

# ── Safety limits ─────────────────────────────────────────────────────────────
MAX_SPEED_MS       = 1.0    # m/s — maximum forward speed
MAX_TURN_RATE_RPS  = 1.0    # rad/s — maximum rotation rate
MAX_TILT_DEG       = 45.0   # degrees — emergency stop threshold
WATCHDOG_MS        = 300    # milliseconds — watchdog timeout

# ── Mode flags ────────────────────────────────────────────────────────────────
COMPETITION_LOCK   = False  # set True to disable JARVIS and REMOTE on race day

# ── Display ───────────────────────────────────────────────────────────────────
DISPLAY_WIDTH  = 128   # pixels (SSD1306 OLED)
DISPLAY_HEIGHT = 64    # pixels
```

---

### Step 2 — Update `src/hal/interface.py` — Add `update_display`

Add this new abstract method to `HardwareInterface`:

```python
# PSEUDOCODE — add this method inside HardwareInterface, after shutdown()

    @abstractmethod
    def update_display(self, mode: str, battery_v: float) -> None:
        """
        Show the current mode and battery voltage on the physical display.

        Parameters:
            mode      — the mode name as a string, e.g. "NORMAL", "SAFE_PARK"
            battery_v — battery voltage as a float, e.g. 11.4

        On the real robot: writes to the OLED/LCD screen.
        In simulation: just prints a one-line status to the terminal.

        Body: just pass
        """
```

---

### Step 3 — Update `SimDriver` — Add `update_display`

```python
# PSEUDOCODE — add this method inside SimDriver

    def update_display(self, mode: str, battery_v: float) -> None:
        print(f"[DISPLAY] Mode: {mode:<10}  Battery: {battery_v:.1f} V")
```

---

### Step 4 — Update `RealDriver` — Add `update_display` stub

```python
# PSEUDOCODE — add this method inside RealDriver

    def update_display(self, mode: str, battery_v: float) -> None:
        raise NotImplementedError("Real display driver not implemented yet — Phase 10")
```

---

### Step 5 — Create `src/controller/kinematics.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

import math
import numpy
from config.settings import WHEEL_ANGLES_RAD, WHEEL_RADIUS_M, FRAME_RADIUS_M


class Kinematics:
    """
    3-wheel inverse kinematics for the Wrecking Ball spherical robot.

    Takes a desired robot velocity (vx, vy, ωz) and returns the
    normalised speed command for each wheel (-1.0 to +1.0).

    Coordinate frame (looking down from above):
        +x = right
        +y = forward
        +ωz = counter-clockwise rotation
    """

    def __init__(
        self,
        wheel_radius: float = WHEEL_RADIUS_M,
        frame_radius: float = FRAME_RADIUS_M,
    ):
        self.r = wheel_radius
        self.L = frame_radius

        # Build the 3×3 kinematics matrix M once at init time.
        # Row i = [-sin(θ_i), cos(θ_i), L] / r
        # Multiplying M × [vx, vy, ωz]^T gives [ω_B, ω_L, ω_R].
        rows = []
        for key in ("B", "L", "R"):
            theta = WHEEL_ANGLES_RAD[key]
            row = [
                -math.sin(theta) / self.r,
                 math.cos(theta) / self.r,
                 self.L          / self.r,
            ]
            rows.append(row)

        self._M = numpy.array(rows)   # shape (3, 3)

    def compute(
        self,
        vx: float,
        vy: float,
        omega_z: float,
    ) -> tuple[float, float, float]:
        """
        Compute wheel speeds for a desired body velocity.

        Parameters:
            vx      — lateral speed  m/s  (+x = right)
            vy      — forward speed  m/s  (+y = forward)
            omega_z — rotation rate  rad/s (+ωz = CCW)

        Returns:
            (w_B, w_L, w_R) — wheel angular velocities in rad/s

        Steps:
        1. Build the input vector:
               v_vec = numpy.array([vx, vy, omega_z])

        2. Multiply:
               w_vec = self._M @ v_vec        # shape (3,)

        3. Return:
               return float(w_vec[0]), float(w_vec[1]), float(w_vec[2])
               # (w_B, w_L, w_R) in rad/s
        """

    def normalise(
        self,
        w_B: float,
        w_L: float,
        w_R: float,
        max_wheel_speed_rps: float = 31.4,   # 300 rpm → rad/s = 300 × 2π/60
    ) -> tuple[float, float, float]:
        """
        Normalise wheel speeds to the range -1.0 to +1.0.

        The motor driver accepts -1.0 to +1.0 (percentage of max speed).
        This function scales ALL three speeds proportionally so the fastest
        wheel is at ±1.0 and the others keep their relative ratio.

        Steps:
        1. speeds = [w_B, w_L, w_R]
        2. peak = max(abs(s) for s in speeds)
        3. If peak == 0.0 or peak <= max_wheel_speed_rps:
               # no scaling needed — just divide by max_wheel_speed_rps
               return tuple(s / max_wheel_speed_rps for s in speeds)
           Else:
               # scale so the fastest wheel is exactly 1.0
               return tuple(s / peak for s in speeds)
        """
```

**Verify the kinematics:**
```bash
uv run python -c "
from src.controller.kinematics import Kinematics
k = Kinematics()

print('--- Forward (vy=0.5 m/s) ---')
w = k.compute(0.0, 0.5, 0.0)
print(f'  B={w[0]:.3f}  L={w[1]:.3f}  R={w[2]:.3f}')
print(f'  Expect: B≈0, L and R opposite signs')

print()
print('--- Rotate CW (ωz=-1.0 rad/s) ---')
w = k.compute(0.0, 0.0, -1.0)
print(f'  B={w[0]:.3f}  L={w[1]:.3f}  R={w[2]:.3f}')
print(f'  Expect: all same sign (all wheels push same direction)')

print()
print('--- Normalise test ---')
n = k.normalise(*k.compute(0.0, 1.0, 0.0))
print(f'  Normalised: B={n[0]:.3f}  L={n[1]:.3f}  R={n[2]:.3f}')
print(f'  Expect: all values between -1.0 and +1.0')
"
```

---

### Step 6 — Create `src/controller/controller.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

from src.hal.interface import HardwareInterface
from src.safety.safety_layer import SafetyLayer
from src.controller.kinematics import Kinematics
from config.settings import MAX_SPEED_MS, MAX_TURN_RATE_RPS


class Controller:
    """
    Takes a desired heading and speed from the Planner,
    applies IMU tilt correction, runs inverse kinematics,
    and sends the result through SafetyLayer to the HAL.
    """

    def __init__(self, hal: HardwareInterface, safety: SafetyLayer):
        self.hal      = hal
        self.safety   = safety
        self.kin      = Kinematics()

    def drive(
        self,
        vy: float,          # forward speed, -1.0 to +1.0 (fraction of MAX_SPEED_MS)
        steer: float,       # steering demand, -1.0 (full left) to +1.0 (full right)
        jarvis_mode: bool = False,
    ) -> bool:
        """
        Convert a high-level drive command into three wheel speeds.
        Returns True if the command reached the motors, False if blocked by safety.

        Steps:
        1. Scale to real units:
               vy_ms    = vy    * MAX_SPEED_MS       # m/s
               omega_z  = -steer * MAX_TURN_RATE_RPS  # rad/s (negative = steer right = CW)
               # Why negative? steer > 0 means "gap is to the right, turn right"
               # Turning right = clockwise = negative ωz in our frame.

        2. Apply IMU tilt correction:
               imu = self.hal.read_imu()
               # If the body is tilted forward (pitch > 0), the camera sees the ground.
               # Reduce forward speed proportionally to prevent overcorrection.
               tilt_factor = max(0.0, 1.0 - abs(imu["pitch"]) / 45.0)
               vy_ms = vy_ms * tilt_factor

        3. Compute wheel speeds:
               w_B, w_L, w_R = self.kin.compute(0.0, vy_ms, omega_z)
               n_B, n_L, n_R = self.kin.normalise(w_B, w_L, w_R)

        4. Send through safety layer:
               return self.safety.send_speeds(n_B, n_L, n_R, jarvis_mode=jarvis_mode)
               # Note: HAL method is set_motor_speeds(left, right, back)
               # but we now use (B, L, R) naming — update the HAL signature in Phase 10
               # For now: treat n_B as "back", n_L as "left", n_R as "right"

    def stop(self) -> None:
        """Stop all motors immediately."""
        self.safety.send_speeds(0.0, 0.0, 0.0)
```

---

### Step 7 — Create `src/planner/planner.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

from src.perception.result import PerceptionResult

# How aggressively to steer toward the gap centre.
# 1.0 = one pixel of error = 1/320 of full steering.
STEER_GAIN = 1.0 / 320.0

# Default forward speed fraction when cones are visible.
NORMAL_SPEED  = 0.5
# Slower speed when gap is narrow or cones are very close.
CAUTIOUS_SPEED = 0.25
# Gap width threshold below which we slow down (pixels).
NARROW_GAP_PX  = 100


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
            vy    — forward speed fraction,  0.0 = stopped, +1.0 = full ahead
            steer — steering fraction, -1.0 = full left, +1.0 = full right

        Steps:
        1. If not result.cones_detected:
               # No cones visible — drive slowly straight and hope to find them
               return (CAUTIOUS_SPEED, 0.0)

        2. Compute steering from the gap centre error:
               steer = result.steering_error * STEER_GAIN
               # steering_error is in pixels: +ve = gap is right → steer right (+steer)
               steer = max(-1.0, min(1.0, steer))   # clamp to -1..+1

        3. Choose forward speed:
               if result.gap_width < NARROW_GAP_PX:
                   vy = CAUTIOUS_SPEED    # tight gap → go slower
               else:
                   vy = NORMAL_SPEED

        4. return (vy, steer)
        """
```

---

### Step 8 — Write `tests/test_kinematics.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

import math
import pytest
from src.controller.kinematics import Kinematics


def test_forward_motion_back_wheel_near_zero():
    """
    Pure forward motion (vy > 0, vx=0, ωz=0):
    Back wheel (θ=90°) contributes vy·cos(90°) = 0 → near zero.
    """
    k = Kinematics()
    w_B, w_L, w_R = k.compute(vx=0.0, vy=1.0, omega_z=0.0)

    assert abs(w_B) < 0.01, "Back wheel should contribute ~0 to pure forward motion"


def test_forward_motion_left_right_opposite_signs():
    """
    Pure forward motion: L and R wheels must spin in opposite directions.
    """
    k = Kinematics()
    w_B, w_L, w_R = k.compute(vx=0.0, vy=1.0, omega_z=0.0)

    assert w_L * w_R < 0, "L and R wheels must have opposite signs for forward motion"


def test_pure_rotation_all_wheels_same_sign():
    """
    Pure rotation (ωz ≠ 0, vx=0, vy=0): all wheels must have the same sign.
    """
    k = Kinematics()
    w_B, w_L, w_R = k.compute(vx=0.0, vy=0.0, omega_z=1.0)

    # All positive (CCW rotation)
    assert w_B > 0 and w_L > 0 and w_R > 0, "All wheels same direction for pure rotation"


def test_normalise_clamps_to_one():
    """
    normalise() must keep all values in the range -1.0 to +1.0.
    """
    k = Kinematics()
    # Very high speed to force normalisation
    w_B, w_L, w_R = k.compute(vx=0.0, vy=100.0, omega_z=0.0)
    n_B, n_L, n_R = k.normalise(w_B, w_L, w_R)

    for n in (n_B, n_L, n_R):
        assert -1.0 <= n <= 1.0, f"Normalised speed {n} is out of range!"
```

---

### Step 9 — Write `tests/test_planner.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

from src.planner.planner import Planner, CAUTIOUS_SPEED, NORMAL_SPEED
from src.perception.result import PerceptionResult, ConeDetection


def test_no_cones_returns_cautious_straight():
    """No cones → drive slowly straight."""
    planner = Planner()
    result  = PerceptionResult()   # empty — no cones

    vy, steer = planner.plan(result)

    assert vy == CAUTIOUS_SPEED
    assert steer == 0.0


def test_centred_gap_returns_zero_steer():
    """When the gap is exactly centred, steering must be zero."""
    planner = Planner()

    # Two cones, perfectly symmetrical
    cones = [
        ConeDetection(cx=200, cy=240, area=500, side="left"),
        ConeDetection(cx=440, cy=240, area=500, side="right"),
    ]
    result = PerceptionResult(
        cones=cones,
        gap_centre_x=320,   # exactly centred
        gap_width=240,
    )

    vy, steer = planner.plan(result)

    assert steer == 0.0
    assert vy == NORMAL_SPEED
```

---

### Step 10 — Run All Tests

```bash
uv run pytest tests/ -v
```

**What you should see (23 tests):**

```
tests/test_sim_driver.py::...             (4)   PASSED ✅
tests/test_safety_layer.py::...           (5)   PASSED ✅
tests/test_mode_machine.py::...           (3)   PASSED ✅
tests/test_perception.py::...             (4-5) PASSED ✅
tests/test_kinematics.py::...             (4)   PASSED ✅
tests/test_planner.py::...                (2)   PASSED ✅

23 passed in 0.XXs  🟢
```

---

### Step 11 — Commit

```bash
git add .
git commit -m "Phase 5: Kinematics, Controller, Planner + display HAL + 23 passing tests"
```

---

## 📁 New Files in Phase 5

| File | Purpose |
|------|---------|
| `config/settings.py` | ARM_ANGLE_DEG, WHEEL_RADIUS_M, FRAME_RADIUS_M, all tuning constants |
| `src/controller/kinematics.py` | 3×3 inverse kinematics matrix — `compute()` and `normalise()` |
| `src/controller/controller.py` | `Controller` — combines kinematics + IMU tilt + safety |
| `src/planner/planner.py` | `Planner` — reads PerceptionResult → (vy, steer) |
| `tests/test_kinematics.py` | 4 kinematics tests |
| `tests/test_planner.py` | 2 planner tests |

Updated files:
- `src/hal/interface.py` — `update_display()` abstract method added
- `src/drivers/sim_driver.py` — `update_display()` fake impl added
- `src/drivers/real_driver.py` — `update_display()` stub added

---

## ⚠️ Common Mistakes

| Mistake | Fix |
|---------|-----|
| `FRAME_RADIUS_M` wrong | Measure your actual frame — the kinematics are sensitive to `L`. A 10% error in L = 10% error in turning radius |
| Steering sign reversed (robot steers away from gap) | Flip the sign in the `steer` formula: `steer = -result.steering_error * STEER_GAIN` |
| `compute()` returns values > 31.4 rad/s | That's correct — it's raw rad/s. Always call `normalise()` before `send_speeds()` |
| Forgetting to update HAL interface AND both drivers | If you add a method to `HardwareInterface`, it must be added to both `SimDriver` and `RealDriver` or you get `TypeError` |
| `config/settings.py` can't be imported | Add an empty `config/__init__.py` so Python treats it as a package |

---

## ✅ Phase 5 Success Checklist

- [ ] 🟢 `uv run pytest tests/ -v` → **23 passed** in green
- [ ] 🟢 Kinematics verify: forward motion → B ≈ 0, L and R opposite signs
- [ ] 🟢 Kinematics verify: rotation → all same sign
- [ ] 🟢 `update_display()` exists in `HardwareInterface`, `SimDriver`, `RealDriver`
- [ ] 🟢 `config/settings.py` exists with all constants
- [ ] 🟢 Git commit done

---

## 🎊 What You Have After Phase 5

The robot now has a complete drive chain in simulation:

```
Camera frame
   → Perception (cones)
      → Planner (vy, steer)
         → Controller (IMU corrected)
            → Kinematics (3 wheel speeds)
               → SafetyLayer (clamped + validated)
                  → SimDriver (printed to terminal)
```

Every step is tested. The robot drives itself — in your head — from camera pixel to motor command. 🏁

---

## 🎉 When Done

Tell me **"Phase 5 done!"** and we move to **Phase 6 — FastAPI Server & Remote Mode** 🌐

In Phase 6 you will:
- Wrap the robot brain in a FastAPI server
- Build the WebSocket handler for the phone joystick
- Test Remote mode: move the joystick on your phone, see the SimDriver print motor commands
- Add the watchdog to the WebSocket connection

Your phone controls the simulated robot for the first time. 📱

---

*Phase 5 — Controller: 3-Wheel Kinematics & Planner*

