# 🗺️ Phase 12 — Navigation Adapted to Chain-Drive + Ballast Robot

> **Stop after this phase and tell me "Phase 12 done!" when finished!**

---

## 🎯 Goal

Phase 11 built the **hardware abstraction and physics** for the new chain-drive + ballast robot. Now we wire it all together: a **full navigation stack** that:

- Smooths ballast steering commands (the ballast takes ~0.5 s to slide — sudden jumps do nothing useful)
- Rewrites the **Planner** to output `(vy, steer)` pairs from cone perception
- Updates **all four sector navigators** with the correct speeds and physics-aware logic
- Updates **CourseNavigator** with real sector timing thresholds
- Provides a **Matplotlib 2-D top-down simulator** (replaces PyBullet, which won't install on Windows)
- Adds 5 regression tests

By the end you will be able to run `uv run python sim/track_sim.py` and **watch your robot cruise through all four sectors** of the 75 m Techfest track. 🏁

---

## 🏗️ Architecture

```
 ┌───────────────────────────────────────────────────────────────┐
 │                     CourseNavigator                           │
 │  ┌──────────┐  frame  ┌──────────────────┐  (vy, steer_raw) │
 │  │  Clock   │────────▶│  SectorXxx.      │                   │
 │  │ elapsed  │         │  process(frame)  │                   │
 │  └──────────┘         └────────┬─────────┘                   │
 │                                │                             │
 │               ┌────────────────▼──────────────┐              │
 │               │       SteeringSmoother         │              │
 │               │  rate-limits steer to ±0.5/s   │              │
 │               └────────────────┬──────────────┘              │
 └────────────────────────────────┼────────────────────────────-┘
                                  │ (vy, steer_smooth)
                    ┌─────────────▼──────────────┐
                    │         Controller          │
                    │  drive(vy, steer)           │
                    │  → set_drive_power(power)   │
                    │  → set_ballast_position(pos)│
                    └─────────────┬──────────────┘
                                  │
              ┌───────────────────▼──────────────────┐
              │             HAL / SimDriver            │
              │  Pendulum physics (lean → yaw rate)   │
              └──────────────────────────────────────┘

Sector timeline (time since start):
  0 ──────── 11s ────────────── 51s ──────────────── 95s ──────▶
  │  RUNWAY  │      RAMP        │    CONE  ZONE      │ PENDULUM │
  │  v=0.7   │  v=0.5 (0.3*)   │  v=0.45, steer×1.5 │ burst/wait│
  │  15 m    │     20 m        │       20 m          │   20 m   │
  └──────────┴─────────────────┴────────────────────┴──────────┘
              *IMU pitch > 15° → reduce to 0.3
```

---

## 📂 Files Changed

| File | Action | Purpose |
|------|--------|---------|
| `src/navigator/steering_smoother.py` | **NEW** | Rate-limits ballast commands to ≤0.5 normalized/s |
| `src/planner/planner.py` | **REWRITE** | Cone-based `(vy, steer)` planner |
| `src/navigator/sector_runway.py` | **UPDATE** | Uses Planner, speed 0.7 |
| `src/navigator/sector_ramp.py` | **UPDATE** | Uses Planner, speed 0.5, IMU-aware |
| `src/navigator/sector_cone_zone.py` | **UPDATE** | Uses Planner, speed 0.45, steer×1.5 |
| `src/navigator/sector_pendulum.py` | **UPDATE** | Stop-and-burst timing logic |
| `src/navigator/course_navigator.py` | **REWRITE** | Real sector timing + SteeringSmoother |
| `sim/track_sim.py` | **NEW** | Matplotlib 2-D top-down track simulation |
| `tests/test_navigator_v2.py` | **NEW** | 5 regression tests |

---

## 📁 Directory Check

Before writing any code, confirm your project tree looks like this:

```
The-Wreckers/
├── config/
│   └── settings.py          ← Phase 11
├── src/
│   ├── hal/
│   │   └── interface.py     ← Phase 11
│   ├── drivers/
│   │   └── sim_driver.py    ← Phase 11
│   ├── controller/
│   │   ├── ballast_kinematics.py  ← Phase 11
│   │   └── controller.py    ← Phase 11
│   ├── safety/
│   │   └── safety_layer.py  ← Phase 11
│   ├── navigator/           ← we update these
│   └── planner/             ← we update these
├── sim/                     ← NEW this phase
├── tests/
│   └── test_navigator_v2.py ← NEW this phase
└── phases/
    └── phase_12_navigation_adapted.md
```

Create missing folders now:

```bash
mkdir -p sim
mkdir -p src/planner
```

On Windows (PowerShell):
```powershell
New-Item -ItemType Directory -Force -Path sim
New-Item -ItemType Directory -Force -Path src\planner
New-Item -ItemType Directory -Force -Path src\navigator
```

---

## 🔧 Step 1 — `src/navigator/steering_smoother.py` (NEW)

**What it does:** The ballast block takes ~0.5 s to slide 3.5 in. If we slam the steer command to ±1 instantly, nothing happens for half a second, then we over-shoot. The `SteeringSmoother` rate-limits changes to `MAX_RATE = 0.5` normalized units per second, so the ballast always tracks the command smoothly.

```python
# src/navigator/steering_smoother.py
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

    MAX_RATE: float = 0.5  # normalised units per second

    def __init__(self, dt: float = 0.05) -> None:
        """
        Parameters
        ----------
        dt : float
            Control-loop timestep in seconds (default 50 ms → 20 Hz).
        """
        self._pos: float = 0.0  # current smoothed steer position
        self._dt: float = dt

    # ------------------------------------------------------------------
    def update(self, target: float) -> float:
        """
        Step the smoother toward *target* by at most MAX_RATE * dt.

        Parameters
        ----------
        target : float
            Desired steer in [-1.0, +1.0].

        Returns
        -------
        float
            New smoothed steer position, clamped to [-1.0, +1.0].
        """
        # 1. Clamp target to safe range
        target = max(-1.0, min(1.0, target))

        # 2. Maximum allowed step this tick
        max_step = self.MAX_RATE * self._dt

        # 3. Move toward target by at most max_step
        error = target - self._pos
        step = max(-max_step, min(max_step, error))
        self._pos += step

        # 4. Final clamp (floating-point safety)
        self._pos = max(-1.0, min(1.0, self._pos))
        return self._pos

    # ------------------------------------------------------------------
    def reset(self) -> None:
        """Reset smoothed position to zero (e.g., between runs)."""
        self._pos = 0.0

    @property
    def position(self) -> float:
        """Read current smoothed steer position without updating."""
        return self._pos
```

---

## 🔧 Step 2 — `src/planner/planner.py` (REWRITE)

**What it does:** Takes a perception dict (cone list + gap centre) and returns `(vy, steer)`. Uses proportional control — the further a bounding cone is from centre, the stronger the steering correction. A dead-band of ±0.05 ignores sensor noise.

> [!IMPORTANT]
> **Steer sign convention** (matches HAL):
> - `steer > 0` → ballast slides right → lean right → robot turns **right**
> - `steer < 0` → ballast slides left  → lean left  → robot turns **left**
>
> RED cone = right boundary → robot drifting right → steer **left** (negative).
> YELLOW cone = left boundary → robot drifting left → steer **right** (positive).

```python
# src/planner/planner.py
"""
Planner — converts perception results into (vy, steer) drive commands.

Perception dict schema
----------------------
{
    "cones": [
        {"color": "red"|"yellow", "cx": float, "cy": float, "area": float},
        ...
    ],
    "gap_center_x": float   # normalised -1..+1; 0 = image centre
}

Output
------
(vy: float, steer: float)
    vy    — forward speed, 0.0–1.0 (caller sets sector speed)
    steer — lateral demand, -1.0 (full left) to +1.0 (full right)
"""

from __future__ import annotations

from typing import Any


DEAD_BAND = 0.05  # ignore |steer_error| smaller than this


class Planner:
    """
    Proportional cone-following planner.

    The planner does **not** know about the physical ballast; it outputs a
    normalised steer in [-1, 1].  The CourseNavigator feeds that through a
    SteeringSmoother before sending it to the Controller.
    """

    def __init__(self, base_speed: float = 0.7) -> None:
        """
        Parameters
        ----------
        base_speed : float
            Default forward speed returned when no sector override is active.
        """
        self._base_speed = base_speed

    # ------------------------------------------------------------------
    def plan(self, perception: dict[str, Any]) -> tuple[float, float]:
        """
        Compute (vy, steer) from a perception result.

        Parameters
        ----------
        perception : dict
            See module docstring for schema.

        Returns
        -------
        (vy, steer) : tuple[float, float]
        """
        cones: list[dict] = perception.get("cones", [])
        gap_cx: float = perception.get("gap_center_x", 0.0)

        # --- separate cones by colour ----------------------------------
        red_cones    = [c for c in cones if c.get("color") == "red"]
        yellow_cones = [c for c in cones if c.get("color") == "yellow"]

        steer = self._compute_steer(red_cones, yellow_cones, gap_cx)
        vy    = self._base_speed
        return (vy, steer)

    # ------------------------------------------------------------------
    def _compute_steer(
        self,
        red_cones: list[dict],
        yellow_cones: list[dict],
        gap_cx: float,
    ) -> float:
        """
        Core steering logic.

        Priority (highest first):
          1. Both red and yellow present → steer toward gap centre.
          2. Red only  → steer left  (negative).
          3. Yellow only → steer right (positive).
          4. No cones   → use gap_center_x; if also zero, steer=0.
        """
        if red_cones and yellow_cones:
            # --- both visible: aim for the gap centre ------------------
            # gap_center_x = 0 means we are perfectly centred.
            # positive gap_cx → gap is right of centre → steer right.
            steer = gap_cx  # already normalised
        elif red_cones:
            # --- red cone on the right: we are drifting right ----------
            # Use the closest (largest area) red cone.
            closest = max(red_cones, key=lambda c: c.get("area", 0.0))
            cx = closest.get("cx", 0.0)   # 0 = centre, +1 = right edge
            # cx near +1 → cone is far right → boundary close → steer hard left
            steer = -cx  # negative = steer left
        elif yellow_cones:
            # --- yellow cone on the left: we are drifting left ---------
            closest = max(yellow_cones, key=lambda c: c.get("area", 0.0))
            cx = closest.get("cx", 0.0)   # negative values = left side
            # cx near -1 → cone is far left → steer hard right
            steer = -cx  # e.g. cx=-0.7 → steer=+0.7
        else:
            # --- no cones visible at all: use gap centre estimate ------
            steer = gap_cx

        # --- dead-band -------------------------------------------------
        if abs(steer) < DEAD_BAND:
            steer = 0.0

        # --- clamp output ----------------------------------------------
        steer = max(-1.0, min(1.0, steer))
        return steer
```

---

## 🔧 Step 3 — Sector Navigators

Each sector navigator has a `process(frame)` method that:
1. Runs perception (or uses a stub in this phase)
2. Calls the Planner
3. Returns a status dict

We also store a reference to the **Controller** so the CourseNavigator can call it after smoothing.

> [!NOTE]
> In this phase, `process(frame)` accepts a raw camera frame but we stub perception with a simple function that reads pre-canned cone data from the frame dict (which the simulator passes). This keeps the navigator testable without a real camera.

### 3a — `src/navigator/sector_runway.py`

```python
# src/navigator/sector_runway.py
"""
Runway sector navigator (0–15 m, 0–11 s).

Straightforward cone-following at cruise speed.
Cones are well-spaced; standard Planner output is sufficient.
"""

from __future__ import annotations

from src.planner.planner import Planner


class SectorRunway:
    """Navigate the runway sector at cruise speed."""

    SPEED: float = 0.7  # normalised cruise speed

    def __init__(self, controller=None) -> None:
        """
        Parameters
        ----------
        controller : Controller | None
            Injected controller reference (used by CourseNavigator after smoothing).
        """
        self._controller = controller
        self._planner = Planner(base_speed=self.SPEED)

    # ------------------------------------------------------------------
    def process(self, frame: dict) -> dict:
        """
        Parameters
        ----------
        frame : dict
            Must contain a 'perception' key with the perception dict.

        Returns
        -------
        dict  {"sector": "runway", "vy": float, "steer": float}
        """
        perception = frame.get("perception", {"cones": [], "gap_center_x": 0.0})
        vy, steer = self._planner.plan(perception)

        # Override vy with sector speed (Planner base_speed already set, but
        # explicit assignment makes intent clear and survives Planner changes).
        vy = self.SPEED

        return {"sector": "runway", "vy": vy, "steer": steer}
```

---

### 3b — `src/navigator/sector_ramp.py`

```python
# src/navigator/sector_ramp.py
"""
Ramp sector navigator (15–35 m, 11–51 s).

Reduced speed for the incline.  If the IMU pitch exceeds 15 degrees,
speed drops further to 0.3 to prevent the robot from charging the ramp.
Lateral cone-following is unchanged.
"""

from __future__ import annotations

import math

from src.planner.planner import Planner


class SectorRamp:
    """Navigate the inclined ramp sector."""

    SPEED_NORMAL: float = 0.5   # nominal ramp speed
    SPEED_STEEP: float  = 0.3   # reduced speed when pitch > 15°
    PITCH_THRESHOLD_DEG: float = 15.0

    def __init__(self, controller=None) -> None:
        self._controller = controller
        self._planner = Planner(base_speed=self.SPEED_NORMAL)

    # ------------------------------------------------------------------
    def process(self, frame: dict) -> dict:
        """
        Parameters
        ----------
        frame : dict
            Keys:
              'perception'  → cone perception dict
              'imu'         → dict with 'pitch_deg' (float)

        Returns
        -------
        dict  {"sector": "ramp", "vy": float, "steer": float}
        """
        perception = frame.get("perception", {"cones": [], "gap_center_x": 0.0})
        imu        = frame.get("imu", {})

        pitch_deg: float = imu.get("pitch_deg", 0.0)

        _, steer = self._planner.plan(perception)

        # Speed decision based on ramp steepness
        if abs(pitch_deg) > self.PITCH_THRESHOLD_DEG:
            vy = self.SPEED_STEEP
        else:
            vy = self.SPEED_NORMAL

        return {"sector": "ramp", "vy": vy, "steer": steer}
```

---

### 3c — `src/navigator/sector_cone_zone.py`

```python
# src/navigator/sector_cone_zone.py
"""
Cone Zone sector navigator (35–55 m, 51–95 s).

The cones are tighter and the minimum turn radius is ~2.5 m at this speed.
Two key adaptations:
  1. Speed reduced to 0.45 to give more time for ballast to respond.
  2. Steer is amplified ×1.5 (clamped) so the planner's small errors
     produce larger ballast corrections — essential for tight gaps.
  3. Anticipation: if the gap is offset by > 0.3, we start steering
     immediately (don't wait for a cone to reach the edge of frame).
"""

from __future__ import annotations

from src.planner.planner import Planner

STEER_AMP          = 1.5    # amplification factor for steer signal
ANTICIPATION_THRESH = 0.3   # gap_center_x offset that triggers early steer


class SectorConeZone:
    """Navigate the tight cone zone sector with amplified steering."""

    SPEED: float = 0.45

    def __init__(self, controller=None) -> None:
        self._controller = controller
        self._planner = Planner(base_speed=self.SPEED)

    # ------------------------------------------------------------------
    def process(self, frame: dict) -> dict:
        """
        Parameters
        ----------
        frame : dict
            Must contain 'perception' key.

        Returns
        -------
        dict  {"sector": "cone_zone", "vy": float, "steer": float}
        """
        perception = frame.get("perception", {"cones": [], "gap_center_x": 0.0})
        gap_cx: float = perception.get("gap_center_x", 0.0)

        _, steer = self._planner.plan(perception)

        # Anticipation: if gap is significantly off-centre, amplify now
        if abs(gap_cx) > ANTICIPATION_THRESH:
            # Use gap_cx directly as an early correction signal
            # (gap_cx is proportional to how far we are from the centre line)
            early_correction = gap_cx * STEER_AMP
            # Blend: take whichever is larger in magnitude
            if abs(early_correction) > abs(steer * STEER_AMP):
                steer = early_correction
            else:
                steer = steer * STEER_AMP
        else:
            steer = steer * STEER_AMP

        # Clamp to valid range
        steer = max(-1.0, min(1.0, steer))

        return {"sector": "cone_zone", "vy": self.SPEED, "steer": steer}
```

---

### 3d — `src/navigator/sector_pendulum.py`

```python
# src/navigator/sector_pendulum.py
"""
Pendulum sector navigator (55–75 m, 95 s onward).

Strategy: stop-and-burst.
  - Wait for the pendulum to swing to the side (wait phase: 1.5 s).
  - Burst through the gap at vy=0.8, steer=0 (burst phase: 0.8 s).
  - Repeat until the sector is complete.

The navigator does NOT use the camera for pendulum detection in this
implementation; it relies purely on timing.  A future phase can add
computer-vision pendulum tracking.
"""

from __future__ import annotations

import time


BURST_DURATION_S: float = 0.8   # seconds to drive through gap
WAIT_DURATION_S:  float = 1.5   # seconds to wait for pendulum to clear
BURST_SPEED:      float = 0.8   # forward speed during burst
WAIT_SPEED:       float = 0.0   # stationary during wait


class SectorPendulum:
    """Stop-and-burst pendulum avoidance navigator."""

    def __init__(self, controller=None) -> None:
        self._controller = controller
        self._phase: str = "wait"           # "wait" or "burst"
        self._phase_start: float = time.monotonic()

    # ------------------------------------------------------------------
    def _elapsed_in_phase(self) -> float:
        return time.monotonic() - self._phase_start

    def _switch_phase(self, new_phase: str) -> None:
        self._phase = new_phase
        self._phase_start = time.monotonic()

    # ------------------------------------------------------------------
    def process(self, frame: dict) -> dict:
        """
        Parameters
        ----------
        frame : dict
            Not used in timing-only mode; reserved for future CV integration.

        Returns
        -------
        dict  {"sector": "pendulum", "vy": float, "steer": float,
               "phase": str}
        """
        elapsed = self._elapsed_in_phase()

        if self._phase == "wait":
            if elapsed >= WAIT_DURATION_S:
                self._switch_phase("burst")
            vy, steer = WAIT_SPEED, 0.0

        else:  # burst
            if elapsed >= BURST_DURATION_S:
                self._switch_phase("wait")
            vy, steer = BURST_SPEED, 0.0

        return {
            "sector": "pendulum",
            "vy":     vy,
            "steer":  steer,
            "phase":  self._phase,
        }
```

---

## 🔧 Step 4 — `src/navigator/course_navigator.py` (REWRITE)

```python
# src/navigator/course_navigator.py
"""
CourseNavigator — top-level FSM that selects the active sector navigator
based on elapsed time and feeds smoothed commands to the Controller.

Sector time map (seconds since run start):
  0  – 11  : Runway   (15 m at 1.34 m/s ≈ 11 s)
  11 – 51  : Ramp     (20 m at 0.5  m/s ≈ 40 s)
  51 – 95  : Cone Zone(20 m at 0.45 m/s ≈ 44 s)
  95 – ∞   : Pendulum (20 m, variable)
"""

from __future__ import annotations

import time
from typing import Any

from src.navigator.sector_runway    import SectorRunway
from src.navigator.sector_ramp     import SectorRamp
from src.navigator.sector_cone_zone import SectorConeZone
from src.navigator.sector_pendulum  import SectorPendulum
from src.navigator.steering_smoother import SteeringSmoother


# Sector time boundaries (seconds)
SECTOR_TIMES: dict[str, tuple[float, float]] = {
    "runway":    (0.0,  11.0),
    "ramp":      (11.0, 51.0),
    "cone_zone": (51.0, 95.0),
    "pendulum":  (95.0, 9999.0),
}


class CourseNavigator:
    """
    Selects the correct sector navigator and applies steer smoothing.

    Parameters
    ----------
    controller : Controller
        Instantiated Controller from src.controller.controller.
    dt : float
        Control-loop timestep in seconds (default 0.05 s = 20 Hz).
    """

    def __init__(self, controller: Any, dt: float = 0.05) -> None:
        self._controller = controller
        self._dt         = dt
        self._start_time: float | None = None

        # Instantiate sector navigators (all share the same controller ref)
        self._sectors: dict[str, Any] = {
            "runway":    SectorRunway(controller),
            "ramp":      SectorRamp(controller),
            "cone_zone": SectorConeZone(controller),
            "pendulum":  SectorPendulum(controller),
        }

        self._smoother = SteeringSmoother(dt=dt)
        self._current_sector: str = "runway"

    # ------------------------------------------------------------------
    def start(self) -> None:
        """Call once before the first update() to begin timing."""
        self._start_time = time.monotonic()
        self._smoother.reset()

    # ------------------------------------------------------------------
    def _elapsed(self) -> float:
        if self._start_time is None:
            return 0.0
        return time.monotonic() - self._start_time

    # ------------------------------------------------------------------
    def _select_sector(self, elapsed: float) -> str:
        for name, (t_start, t_end) in SECTOR_TIMES.items():
            if t_start <= elapsed < t_end:
                return name
        return "pendulum"  # default after all time has elapsed

    # ------------------------------------------------------------------
    def update(self, frame: dict) -> dict:
        """
        Run one control tick.

        1. Determine current sector from elapsed time.
        2. Call sector.process(frame) → (vy, steer_raw).
        3. Smooth steer through SteeringSmoother.
        4. Call controller.drive(vy, steer_smooth).
        5. Return status dict.

        Parameters
        ----------
        frame : dict
            Sensor frame passed to the sector navigator.

        Returns
        -------
        dict  {sector, vy, steer_raw, steer_smooth, elapsed}
        """
        elapsed = self._elapsed()
        sector_name = self._select_sector(elapsed)
        self._current_sector = sector_name

        result     = self._sectors[sector_name].process(frame)
        vy         = result.get("vy", 0.0)
        steer_raw  = result.get("steer", 0.0)

        # Apply rate-limiting smoother
        steer_smooth = self._smoother.update(steer_raw)

        # Send to controller
        if self._controller is not None:
            self._controller.drive(vy, steer_smooth)

        return {
            "sector":       sector_name,
            "elapsed":      elapsed,
            "vy":           vy,
            "steer_raw":    steer_raw,
            "steer_smooth": steer_smooth,
        }

    @property
    def current_sector(self) -> str:
        return self._current_sector
```

---

## 🔧 Step 5 — `sim/track_sim.py` (NEW — Matplotlib 2-D Simulator)

This is the centrepiece of Phase 12. It shows a **bird's-eye view** of the 75 m track, cone positions, robot trajectory, and live steer arrow. 🎉

```python
# sim/track_sim.py
"""
Wrecking Ball — 2-D top-down Matplotlib track simulation.

Simulates the robot navigating the 75 m Techfest competition track.
Uses SimDriver for pendulum physics and CourseNavigator for control.

Run:
    uv run python sim/track_sim.py
"""

from __future__ import annotations

import sys
import os
import math
import time

import matplotlib
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.animation import FuncAnimation
from matplotlib.patches import FancyArrow

# ---------------------------------------------------------------------------
# Allow imports from project root
# ---------------------------------------------------------------------------
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config.settings     import SHELL_RADIUS_M, CRUISE_SPEED
from src.drivers.sim_driver import SimDriver
from src.hal.interface   import set_drive_power, set_ballast_position
from src.controller.controller import Controller
from src.navigator.course_navigator import CourseNavigator


# ---------------------------------------------------------------------------
# Track geometry  (all units in metres)
# ---------------------------------------------------------------------------
TRACK_LENGTH_M = 75.0
TRACK_WIDTH_M  = 3.0   # approximate corridor width between cones

# Sector boundary x-positions (robot travels in +X direction)
SECTOR_BOUNDARIES = [0.0, 15.0, 35.0, 55.0, 75.0]
SECTOR_NAMES      = ["Runway", "Ramp", "Cone Zone", "Pendulum"]
SECTOR_COLORS     = ["#d4f0ff", "#ffe8c0", "#ffd6e0", "#e0d6ff"]

# Cone layout  (x along track, y lateral; robot starts at y=0 centre)
# RED cones on the right (+y), YELLOW cones on the left (-y)
HALF_W = TRACK_WIDTH_M / 2.0

def _build_cones():
    """Return list of (x, y, color) for all cones on the track."""
    cones = []
    # Place a cone pair every 3 m along the full track
    for x in range(0, 76, 3):
        cones.append((x, +HALF_W, "red"))
        cones.append((x, -HALF_W, "yellow"))
    return cones

CONE_LIST = _build_cones()

# ---------------------------------------------------------------------------
# Simulation parameters
# ---------------------------------------------------------------------------
SIM_DURATION_S = 120.0   # simulate up to 120 s of run
DT             = 0.05    # 50 ms timestep → 20 Hz
FPS            = 20      # animation frames per second (matches 20 Hz)


# ---------------------------------------------------------------------------
# Simple fake perception generator
# ---------------------------------------------------------------------------
def make_perception(robot_x: float, robot_y: float, heading_rad: float) -> dict:
    """
    Generate a synthetic perception dict based on robot position.

    Projects nearby cones into camera space and reports normalised cx values.
    """
    # Only look at cones within 5 m ahead of the robot
    visible_cones = []
    for (cx_w, cy_w, color) in CONE_LIST:
        dx = cx_w - robot_x
        dy = cy_w - robot_y
        # Transform to robot frame
        ahead  =  dx * math.cos(heading_rad) + dy * math.sin(heading_rad)
        lateral= -dx * math.sin(heading_rad) + dy * math.cos(heading_rad)
        if 0.5 < ahead < 6.0:
            # Normalise lateral to [-1, +1] assuming ±1.5 m field of view
            cx_norm = max(-1.0, min(1.0, lateral / 1.5))
            visible_cones.append({
                "color": color,
                "cx":    cx_norm,
                "cy":    0.5,     # always mid-height in image
                "area":  200.0 / (ahead + 0.1),
            })

    # Gap centre: negative of lateral displacement normalised
    gap_center_x = max(-1.0, min(1.0, -robot_y / HALF_W))

    return {"cones": visible_cones, "gap_center_x": gap_center_x}


# ---------------------------------------------------------------------------
# Robot state (simple 2-D kinematic model driven by yaw_rate from SimDriver)
# ---------------------------------------------------------------------------
class RobotState:
    def __init__(self):
        self.x       = 0.0   # metres along track
        self.y       = 0.0   # metres lateral (0 = centre)
        self.heading = 0.0   # radians (0 = straight ahead = +X)
        self.speed   = 0.0   # m/s

    def step(self, speed: float, yaw_rate: float, dt: float):
        """Integrate position with current speed and yaw rate."""
        self.speed    = speed
        self.heading += yaw_rate * dt
        # Clamp heading to keep robot roughly on track
        self.heading  = max(-math.pi / 3, min(math.pi / 3, self.heading))
        vx = speed * math.cos(self.heading)
        vy_lat = speed * math.sin(self.heading)
        self.x += vx * dt
        self.y += vy_lat * dt
        # Soft wall bounce (don't let robot escape the corridor)
        if abs(self.y) > HALF_W * 1.1:
            self.y = math.copysign(HALF_W * 1.1, self.y)
            self.heading = -self.heading * 0.5


# ---------------------------------------------------------------------------
# Main simulation
# ---------------------------------------------------------------------------
def build_sim():
    """Construct all simulation objects and return them."""
    driver     = SimDriver()
    controller = Controller(driver)
    navigator  = CourseNavigator(controller, dt=DT)
    robot      = RobotState()
    return driver, controller, navigator, robot


def run():
    driver, controller, navigator, robot = build_sim()

    # Time tracking
    sim_time    = [0.0]
    trajectory  = {"x": [robot.x], "y": [robot.y]}

    # --- Build figure --------------------------------------------------
    fig, ax = plt.subplots(figsize=(14, 5))
    fig.patch.set_facecolor("#1a1a2e")
    ax.set_facecolor("#1a1a2e")
    ax.set_xlim(-2, TRACK_LENGTH_M + 2)
    ax.set_ylim(-TRACK_WIDTH_M, TRACK_WIDTH_M)
    ax.set_aspect("equal")
    ax.set_xlabel("Distance along track (m)", color="white")
    ax.set_ylabel("Lateral position (m)", color="white")
    ax.tick_params(colors="white")
    for spine in ax.spines.values():
        spine.set_edgecolor("#555577")

    # Draw sector background bands
    for i, (x0, x1) in enumerate(zip(SECTOR_BOUNDARIES[:-1], SECTOR_BOUNDARIES[1:])):
        ax.axvspan(x0, x1, alpha=0.15, color=SECTOR_COLORS[i], zorder=0)
        ax.text((x0 + x1) / 2, TRACK_WIDTH_M * 0.75,
                SECTOR_NAMES[i], ha="center", va="center",
                fontsize=8, color="white", alpha=0.7, zorder=1)

    # Draw track walls
    ax.axhline(+HALF_W,  color="#888888", linewidth=1, linestyle="--", zorder=1)
    ax.axhline(-HALF_W,  color="#888888", linewidth=1, linestyle="--", zorder=1)

    # Draw start/finish lines
    ax.axvline(0,              color="#aaffaa", linewidth=1.5, linestyle=":", zorder=1)
    ax.axvline(TRACK_LENGTH_M, color="#ffaaaa", linewidth=1.5, linestyle=":", zorder=1)

    # Draw static cones
    for (cx, cy, color) in CONE_LIST:
        marker_color = "#ff4444" if color == "red" else "#ffee00"
        ax.plot(cx, cy, "^", markersize=5, color=marker_color,
                markeredgecolor="black", markeredgewidth=0.3, zorder=2)

    # Trajectory line
    traj_line, = ax.plot([], [], "-", color="#44aaff", linewidth=1.5,
                         alpha=0.7, zorder=3, label="Trajectory")

    # Robot circle
    robot_circle = plt.Circle((robot.x, robot.y), SHELL_RADIUS_M,
                               color="#00ccff", zorder=5, alpha=0.9)
    ax.add_patch(robot_circle)

    # Steer arrow (will be redrawn each frame)
    steer_arrow_container: list = [None]

    # HUD text
    hud_text = ax.text(1, TRACK_WIDTH_M * 0.9, "", color="white",
                       fontsize=9, va="top", zorder=6,
                       bbox=dict(boxstyle="round,pad=0.3",
                                 facecolor="#00000080", edgecolor="none"))

    # Legend
    legend_elements = [
        mpatches.Patch(color="#ff4444",  label="Red cone (right wall)"),
        mpatches.Patch(color="#ffee00",  label="Yellow cone (left wall)"),
        mpatches.Patch(color="#00ccff",  label="Robot"),
        mpatches.Patch(color="#44aaff",  label="Trajectory"),
    ]
    ax.legend(handles=legend_elements, loc="upper right",
              facecolor="#1a1a2e", edgecolor="#555577",
              labelcolor="white", fontsize=7)

    ax.set_title("🏁 Wrecking Ball — 2D Track Simulation", color="white",
                 fontsize=12, pad=10)

    # --- Simulation state shared with animation callback ---------------
    nav_started = [False]
    final_status: dict = {}

    def _animate(frame_idx: int):
        nonlocal final_status

        t = sim_time[0]
        if t > SIM_DURATION_S or robot.x >= TRACK_LENGTH_M:
            return

        # --- start navigator once --------------------------------------
        if not nav_started[0]:
            navigator.start()
            nav_started[0] = True

        # --- build perception + imu frame ------------------------------
        perception = make_perception(robot.x, robot.y, robot.heading)
        imu        = {"pitch_deg": 0.0}  # flat in sim; ramp would add ~10°
        sim_frame  = {"perception": perception, "imu": imu}

        # --- run navigator ---------------------------------------------
        status = navigator.update(sim_frame)
        final_status = status

        # --- read back actual speed from driver (pending yaw_rate) ------
        # SimDriver tracks its own speed; query it via a small helper
        actual_speed  = driver.speed if hasattr(driver, "speed") else status["vy"] * CRUISE_SPEED
        actual_yaw    = driver.yaw_rate if hasattr(driver, "yaw_rate") else 0.0

        # --- integrate robot state ------------------------------------
        robot.step(actual_speed, actual_yaw, DT)
        sim_time[0] += DT

        # --- update trajectory -----------------------------------------
        trajectory["x"].append(robot.x)
        trajectory["y"].append(robot.y)
        traj_line.set_data(trajectory["x"], trajectory["y"])

        # --- update robot circle ---------------------------------------
        robot_circle.set_center((robot.x, robot.y))

        # --- update steer arrow ----------------------------------------
        if steer_arrow_container[0] is not None:
            steer_arrow_container[0].remove()
            steer_arrow_container[0] = None

        steer_val = status.get("steer_smooth", 0.0)
        arrow_len = steer_val * 0.8   # scale to metres
        if abs(arrow_len) > 0.02:
            arr = ax.annotate(
                "",
                xy=(robot.x, robot.y + arrow_len),
                xytext=(robot.x, robot.y),
                arrowprops=dict(arrowstyle="->", color="#ff9900", lw=2),
                zorder=7,
            )
            steer_arrow_container[0] = arr

        # --- HUD -------------------------------------------------------
        sector_name = status.get("sector", "?")
        elapsed     = status.get("elapsed", 0.0)
        hud_str = (
            f"t={elapsed:5.1f}s | {sector_name.upper():10s}\n"
            f"x={robot.x:5.1f}m  y={robot.y:+.2f}m\n"
            f"vy={status['vy']:.2f}  steer={steer_val:+.2f}"
        )
        hud_text.set_text(hud_str)
        hud_text.set_x(max(1.0, robot.x - 5))

        return (traj_line, robot_circle, hud_text)

    total_frames = int(SIM_DURATION_S / DT)
    interval_ms  = int(DT * 1000)   # real-time ≈ 50 ms per frame

    anim = FuncAnimation(
        fig, _animate,
        frames=total_frames,
        interval=interval_ms,
        blit=False,
        repeat=False,
    )

    plt.tight_layout()
    plt.show()
    return anim   # keep reference to prevent GC


if __name__ == "__main__":
    _anim = run()
```

> [!TIP]
> If `SimDriver` doesn't expose `.speed` and `.yaw_rate` as properties yet, open `src/drivers/sim_driver.py` (Phase 11) and check the attribute names. The sim will fall back to `status["vy"] * CRUISE_SPEED` and `0.0` yaw gracefully.

---

## 🔧 Step 6 — `tests/test_navigator_v2.py`

```python
# tests/test_navigator_v2.py
"""
Regression tests for Phase 12 navigation stack.

Run:
    uv run pytest tests/test_navigator_v2.py -v
"""

from __future__ import annotations

import time
import sys
import os

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from src.navigator.steering_smoother  import SteeringSmoother
from src.planner.planner              import Planner
from src.navigator.sector_runway      import SectorRunway
from src.navigator.sector_cone_zone   import SectorConeZone
from src.navigator.course_navigator   import CourseNavigator


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _make_perception(
    red_cx: float | None = None,
    yellow_cx: float | None = None,
    gap_center_x: float = 0.0,
) -> dict:
    """Build a minimal perception dict for testing."""
    cones = []
    if red_cx is not None:
        cones.append({"color": "red",    "cx": red_cx,    "cy": 0.5, "area": 100.0})
    if yellow_cx is not None:
        cones.append({"color": "yellow", "cx": yellow_cx, "cy": 0.5, "area": 100.0})
    return {"cones": cones, "gap_center_x": gap_center_x}


def _make_frame(perception: dict) -> dict:
    return {"perception": perception, "imu": {"pitch_deg": 0.0}}


# ---------------------------------------------------------------------------
# Test 1 — SteeringSmoother rate limit
# ---------------------------------------------------------------------------

def test_steering_smoother_rate_limit():
    """
    One update() call must not change the output by more than MAX_RATE * dt.
    """
    dt      = 0.05
    smoother = SteeringSmoother(dt=dt)
    max_step = SteeringSmoother.MAX_RATE * dt  # = 0.025

    # Request a jump straight to +1.0 from 0.0
    result = smoother.update(1.0)

    assert result == pytest.approx(max_step, abs=1e-9), (
        f"Expected smoother to move by {max_step}, got {result}"
    )

    # Another tick — should move by another max_step
    result2 = smoother.update(1.0)
    assert result2 == pytest.approx(2 * max_step, abs=1e-9)


# ---------------------------------------------------------------------------
# Test 2 — Planner steers left when red cone is on the right
# ---------------------------------------------------------------------------

def test_planner_steers_left_when_red_cone_right():
    """
    Red cone at cx=0.7 (right side of image) → robot drifting right
    → planner must output steer < 0 (left).
    """
    planner = Planner(base_speed=0.7)
    perception = _make_perception(red_cx=0.7)
    _, steer = planner.plan(perception)

    assert steer < 0.0, (
        f"Expected steer < 0 (left) when red cone at right, got {steer}"
    )


# ---------------------------------------------------------------------------
# Test 3 — Planner steers right when yellow cone is on the left
# ---------------------------------------------------------------------------

def test_planner_steers_right_when_yellow_cone_left():
    """
    Yellow cone at cx=-0.7 (left side of image) → robot drifting left
    → planner must output steer > 0 (right).
    """
    planner = Planner(base_speed=0.7)
    perception = _make_perception(yellow_cx=-0.7)
    _, steer = planner.plan(perception)

    assert steer > 0.0, (
        f"Expected steer > 0 (right) when yellow cone at left, got {steer}"
    )


# ---------------------------------------------------------------------------
# Test 4 — CourseNavigator selects "ramp" sector after 12 s
# ---------------------------------------------------------------------------

def test_course_navigator_sector_sequence():
    """
    After 12 s of elapsed time, the sector should be 'ramp' (11–51 s window).
    """
    # Use a mock controller that records calls
    class MockController:
        def __init__(self):
            self.calls = []
        def drive(self, vy, steer):
            self.calls.append((vy, steer))

    mock_ctrl = MockController()
    nav = CourseNavigator(controller=mock_ctrl, dt=0.05)

    # Manually set start time 12 s in the past
    nav._start_time = time.monotonic() - 12.0

    frame = _make_frame(_make_perception())
    result = nav.update(frame)

    assert result["sector"] == "ramp", (
        f"Expected 'ramp' at t=12s, got '{result['sector']}'"
    )


# ---------------------------------------------------------------------------
# Test 5 — Cone zone amplifies steer vs runway
# ---------------------------------------------------------------------------

def test_cone_zone_amplified_steer():
    """
    Given the same perception, SectorConeZone must produce a larger |steer|
    than SectorRunway (because cone_zone applies a ×1.5 amplification).
    """
    # Use a perception with a moderate lateral error
    perception = _make_perception(red_cx=0.4)
    frame      = _make_frame(perception)

    runway    = SectorRunway()
    cone_zone = SectorConeZone()

    result_runway    = runway.process(frame)
    result_cone_zone = cone_zone.process(frame)

    steer_runway    = abs(result_runway["steer"])
    steer_cone_zone = abs(result_cone_zone["steer"])

    assert steer_cone_zone >= steer_runway, (
        f"ConeZone steer {steer_cone_zone:.3f} should be >= "
        f"Runway steer {steer_runway:.3f}"
    )
    # Also verify the amplification is actually applying (not both zero)
    assert steer_cone_zone > 0.0, "ConeZone steer should be non-zero for cx=0.4"
```

---

## ✅ Verify Commands

### Run the tests

```bash
uv run pytest tests/test_navigator_v2.py -v
```

Expected output:
```
tests/test_navigator_v2.py::test_steering_smoother_rate_limit          PASSED
tests/test_navigator_v2.py::test_planner_steers_left_when_red_cone_right PASSED
tests/test_navigator_v2.py::test_planner_steers_right_when_yellow_cone_left PASSED
tests/test_navigator_v2.py::test_course_navigator_sector_sequence      PASSED
tests/test_navigator_v2.py::test_cone_zone_amplified_steer             PASSED

5 passed in X.XXs
```

### Run the track simulator

```bash
uv run python sim/track_sim.py
```

A Matplotlib window opens showing:
- Coloured sector bands (blue runway, orange ramp, pink cone zone, purple pendulum)
- Red ▲ cones (right wall) and yellow ▲ cones (left wall)
- Cyan robot circle moving from left to right
- Blue trajectory trail
- Orange steer arrow showing current steering demand
- Live HUD with sector name, position, speed, and steer value

---

## ⚠️ Common Mistakes

| Symptom | Likely Cause | Fix |
|---------|-------------|-----|
| `ModuleNotFoundError: src.planner` | Missing `src/planner/__init__.py` | `touch src/planner/__init__.py` or create an empty file |
| `ModuleNotFoundError: src.navigator` | Missing `src/navigator/__init__.py` | Same — create `__init__.py` |
| `test_course_navigator_sector_sequence` fails with `"runway"` | `_start_time` attribute name mismatch | Check `course_navigator.py` uses `self._start_time` exactly |
| Robot goes straight in sim, no turning | SimDriver `.yaw_rate` attribute name wrong | Check Phase 11 `sim_driver.py` for exact attribute name and update sim |
| Steer arrow flickers or disappears | `annotate()` returns `None` on some mpl versions | Replace with `ax.annotate(...)` and store the result only if non-None |
| `FuncAnimation` closes immediately | `_anim` GC'd | Make sure `run()` returns the anim and you assign it in `__main__` |
| All 5 tests fail with `ImportError` | Running pytest from wrong directory | `cd C:\Users\HP\Documents\The-Wreckers` first |

---

## 🎖️ Success Checklist

- [ ] `src/navigator/steering_smoother.py` created — `SteeringSmoother.update(1.0)` returns ≤ 0.025 on first call
- [ ] `src/planner/planner.py` rewritten — `Planner.plan()` returns `(vy, steer)` tuple
- [ ] `src/navigator/sector_runway.py` updated — returns `{"sector": "runway", ...}`
- [ ] `src/navigator/sector_ramp.py` updated — slows to 0.3 when pitch > 15°
- [ ] `src/navigator/sector_cone_zone.py` updated — steer amplified ×1.5
- [ ] `src/navigator/sector_pendulum.py` updated — stop-and-burst cycling
- [ ] `src/navigator/course_navigator.py` rewritten — correct sector times, SteeringSmoother integrated
- [ ] `sim/track_sim.py` created — Matplotlib window opens, robot moves along track
- [ ] `tests/test_navigator_v2.py` created — **5 / 5 tests pass**
- [ ] No references to old `kinematics.py` or old 3-wheel controller in new files
- [ ] `src/planner/__init__.py` exists (even if empty)
- [ ] `src/navigator/__init__.py` exists (even if empty)

---

## 🔭 What's Coming in Phase 13

Phase 13 will add **real computer vision**:

- OpenCV cone detection (HSV colour thresholding for red and yellow)
- Bounding-box extraction → `cx`, `cy`, `area` → fed directly into the Planner
- Gap estimation from stereo cone pair positions
- Camera calibration script using the 2 × webcam headset boom
- Integration test: plug the CV pipeline into the CourseNavigator loop and watch the robot respond to real video frames

The navigator you built in Phase 12 is **already wired to accept real perception output** — Phase 13 just replaces the fake `make_perception()` stub with real OpenCV output. 🎥

---

*Phase 12 complete — your Wrecking Ball now has a full navigation brain! 🧠🏆*

