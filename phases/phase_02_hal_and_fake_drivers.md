# ⚙️ Phase 2 — Hardware Abstraction Layer & Fake Drivers

> **Stop after this phase and tell me "Phase 2 done!" when finished!**

---

## 🎯 Goal

Give the robot brain a **stable surface to talk to** — so it never touches real hardware directly.

By the end of this phase:
- A `HardwareInterface` abstract class defines the four functions every driver must implement
- A `SimDriver` returns safe dummy data so all robot code runs on your laptop right now
- A `RealDriver` stub exists, waiting for the Raspberry Pi in Phase 10
- Four unit tests prove the `SimDriver` works correctly
- `pytest` is wired into the project and runs green

---

## 🤔 What Is the HAL?

**HAL (Hardware Abstraction Layer)** is a design pattern where your robot code never calls motors, cameras, or sensors directly. Instead it always calls one fixed interface. Behind that interface sit two sets of drivers — one fake, one real.

```
  Robot brain code
  (planner, controller, modes, safety)
            │
            ▼
  ┌─────────────────────┐
  │   HardwareInterface  │   ← the only surface the robot touches
  │  set_motor_speeds()  │
  │  read_imu()          │
  │  get_camera_frame()  │
  │  shutdown()          │
  └──────────┬──────────┘
             │
       ┌─────┴──────┐
       │             │
  ┌────▼────┐  ┌────▼────┐
  │SimDriver│  │RealDriver│
  │(now ✅) │  │(Phase 10)│
  └─────────┘  └─────────┘
```

**The magic:** When the Pi arrives, you swap `SimDriver` for `RealDriver`. The robot brain code changes **zero lines**. This is why the HAL is the most important design decision in the whole project.

---

## 🧠 Three Concepts to Understand First

### 1. Abstract Base Class (ABC)

An ABC is a class where you declare function signatures but leave the bodies empty on purpose. Python enforces that any subclass must fill in every abstract method — if it doesn't, you get a `TypeError` when you try to create an object from it.

| Class | Role |
|-------|------|
| `HardwareInterface` (ABC) | Declares the contract — what functions exist |
| `SimDriver` | Fulfils the contract with fake data |
| `RealDriver` | Will fulfil the contract with real hardware (Phase 10) |

### 2. pytest

`pytest` finds every file named `test_*.py`, runs every function whose name starts with `test_`, and reports pass/fail. A test checks behaviour with **assertions**:

```python
assert result == expected   # passes if True, fails with a clear message if False
```

### 3. NumPy image arrays

A camera frame is a 3D NumPy array: `(height, width, 3)` — rows × columns × RGB channels. Each value is `uint8` (0–255). A black frame is all zeros. The vision code can call `.shape` and run colour filters on it without crashing.

---

## 🏗️ Folder Structure After This Phase

```
The-Wreckers/
└── src/
│   ├── hal/
│   │   ├── __init__.py
│   │   └── interface.py          ← NEW: HardwareInterface ABC
│   └── drivers/
│       ├── __init__.py
│       ├── sim_driver.py         ← NEW: SimDriver (fake, works now)
│       └── real_driver.py        ← NEW: RealDriver (stub, Phase 10)
└── tests/
    ├── conftest.py               ← NEW: empty, helps pytest find src/
    └── test_sim_driver.py        ← NEW: 4 unit tests
```

---

## 🪜 Step-by-Step Instructions

---

### Step 1 — Install Dependencies

```bash
uv add numpy
uv add --dev pytest
```

- `numpy` — needed by `SimDriver` to create fake camera frames
- `pytest` — the test runner (dev-only: not needed on the Pi)

**Verify:**
```bash
uv run python -c "import numpy; print('numpy OK:', numpy.__version__)"
uv run pytest --version
```

Then add this section to the **bottom** of `pyproject.toml`:

```toml
[tool.pytest.ini_options]
pythonpath = ["."]
```

This tells pytest to look for modules from the project root, so `from src.hal.interface import ...` works inside tests.

---

### Step 2 — Create `tests/conftest.py`

Create the file. Leave it **completely empty**.

> Why? pytest looks for `conftest.py` to understand where the test root is. An empty one at `tests/` level is enough — it marks this as a test package.

---

### Step 3 — Create `src/hal/interface.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

from abc import ABC, abstractmethod
import numpy

class HardwareInterface(ABC):
    """
    The contract every hardware driver must follow.
    The robot brain only ever calls these four methods.
    It never knows whether SimDriver or RealDriver is behind them.
    """

    @abstractmethod
    def set_motor_speeds(self, left: float, right: float, back: float) -> None:
        """
        Set the speed of the three omni-wheel motors.

        Each value is a float from -1.0 to +1.0:
            0.0  → stopped
           +1.0  → full speed forward
           -1.0  → full speed reverse

        Body: just pass
        """

    @abstractmethod
    def read_imu(self) -> dict:
        """
        Read the Inertial Measurement Unit.

        Returns a dict with keys:
            "roll"   float  degrees (tilt left/right)
            "pitch"  float  degrees (tilt front/back)
            "yaw"    float  degrees (rotation around vertical)
            "ax"     float  m/s²  acceleration X
            "ay"     float  m/s²  acceleration Y
            "az"     float  m/s²  acceleration Z (9.81 when stationary = gravity)

        Body: just pass
        """

    @abstractmethod
    def get_camera_frame(self) -> numpy.ndarray | None:
        """
        Get the current camera image.

        Returns a NumPy array of shape (480, 640, 3), dtype uint8.
        Returns None if no frame is available.

        Body: just pass
        """

    @abstractmethod
    def shutdown(self) -> None:
        """
        Safely stop everything — motors off, resources released.
        Called when the program exits or on any fault.

        Body: just pass
        """
```

> ⚠️ Every method needs `@abstractmethod`. Without it Python won't enforce that `SimDriver` implements the method — the whole point of the ABC is lost.

**Verify the ABC works** (this should crash with `TypeError` — that's correct!):
```bash
uv run python -c "from src.hal.interface import HardwareInterface; HardwareInterface()"
```
Expected output: `TypeError: Can't instantiate abstract class HardwareInterface...` ✅ That error means it's working.

---

### Step 4 — Create `src/drivers/sim_driver.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

import numpy
from src.hal.interface import HardwareInterface

class SimDriver(HardwareInterface):
    """
    Fake hardware driver for simulation and testing.
    Returns safe dummy data. Never touches real hardware.
    Used in every phase until the Raspberry Pi arrives.
    """

    def __init__(self):
        self.last_speeds = (0.0, 0.0, 0.0)   # store last commanded speeds
        print("[SIM] SimDriver ready — no real hardware connected.")

    def set_motor_speeds(self, left: float, right: float, back: float) -> None:
        store (left, right, back) in self.last_speeds
        print a log line:  f"[SIM] Motors → left={left:.2f}  right={right:.2f}  back={back:.2f}"
        # do NOT move anything — this is simulation only

    def read_imu(self) -> dict:
        return {
            "roll":  0.0,
            "pitch": 0.0,
            "yaw":   0.0,
            "ax":    0.0,
            "ay":    0.0,
            "az":    9.81,   # gravity — what a real IMU reads when stationary
        }

    def get_camera_frame(self) -> numpy.ndarray:
        # Return a black 640×480 RGB image (all zeros)
        return numpy.zeros((480, 640, 3), dtype=numpy.uint8)
        #                   ↑    ↑    ↑
        #                height  width  RGB channels

    def shutdown(self) -> None:
        self.last_speeds = (0.0, 0.0, 0.0)
        print("[SIM] Shutdown called — all motors stopped.")
```

**Verify it loads and runs:**
```bash
uv run python -c "
from src.drivers.sim_driver import SimDriver
sim = SimDriver()
sim.set_motor_speeds(0.5, -0.3, 0.0)
print('IMU:', sim.read_imu())
print('Frame shape:', sim.get_camera_frame().shape)
sim.shutdown()
print('last_speeds after shutdown:', sim.last_speeds)
"
```

Expected output:
```
[SIM] SimDriver ready — no real hardware connected.
[SIM] Motors → left=0.50  right=-0.30  back=0.00
IMU: {'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0, 'ax': 0.0, 'ay': 0.0, 'az': 9.81}
Frame shape: (480, 640, 3)
[SIM] Shutdown called — all motors stopped.
last_speeds after shutdown: (0.0, 0.0, 0.0)
```

---

### Step 5 — Create `src/drivers/real_driver.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

# Real hardware driver — implemented in Phase 10 when the Raspberry Pi arrives.
# Until then, every method raises NotImplementedError loudly.

from src.hal.interface import HardwareInterface

class RealDriver(HardwareInterface):
    """
    Future driver for the physical Raspberry Pi robot.
    Stubs raise NotImplementedError so accidental use fails clearly,
    not mysteriously.
    """

    def set_motor_speeds(self, left: float, right: float, back: float) -> None:
        raise NotImplementedError("Real hardware not connected yet")

    def read_imu(self) -> dict:
        raise NotImplementedError("Real hardware not connected yet")

    def get_camera_frame(self):
        raise NotImplementedError("Real hardware not connected yet")

    def shutdown(self) -> None:
        raise NotImplementedError("Real hardware not connected yet")
```

> 💡 **Why write a stub?** It makes the architecture visible — both drivers live side by side under `HardwareInterface`. It also means accidentally pointing robot code at `RealDriver` gives a clear `NotImplementedError`, not a mysterious crash.

---

### Step 6 — Write `tests/test_sim_driver.py`

```python
# PSEUDOCODE — read it, understand it, then write the Python yourself

from src.drivers.sim_driver import SimDriver


def test_set_motor_speeds_stores_values():
    """set_motor_speeds() must remember the values it was given."""
    sim = SimDriver()
    sim.set_motor_speeds(0.5, -0.3, 0.0)
    assert sim.last_speeds == (0.5, -0.3, 0.0)


def test_read_imu_returns_correct_structure():
    """read_imu() must return a dict with the right keys and gravity on az."""
    sim = SimDriver()
    imu = sim.read_imu()

    assert isinstance(imu, dict)       # it must be a dictionary
    assert "pitch" in imu              # "pitch" key must exist
    assert imu["pitch"] == 0.0         # pitch starts at zero (flat surface)
    assert imu["az"] == 9.81           # gravity — always present on a real IMU


def test_get_camera_frame_correct_shape():
    """get_camera_frame() must return a valid 640×480 RGB uint8 array."""
    sim = SimDriver()
    frame = sim.get_camera_frame()

    assert frame is not None
    assert frame.shape == (480, 640, 3)   # height × width × channels
    assert frame.dtype.name == "uint8"    # values must be 0–255


def test_shutdown_zeros_all_motors():
    """shutdown() must stop all motors even if they were running."""
    sim = SimDriver()
    sim.set_motor_speeds(1.0, 1.0, 1.0)
    assert sim.last_speeds == (1.0, 1.0, 1.0)

    sim.shutdown()
    assert sim.last_speeds == (0.0, 0.0, 0.0)   # all stopped ✅
```

---

### Step 7 — Run the Tests

```bash
uv run pytest tests/ -v
```

**What you should see:**

```
tests/test_sim_driver.py::test_set_motor_speeds_stores_values      PASSED ✅
tests/test_sim_driver.py::test_read_imu_returns_correct_structure  PASSED ✅
tests/test_sim_driver.py::test_get_camera_frame_correct_shape      PASSED ✅
tests/test_sim_driver.py::test_shutdown_zeros_all_motors           PASSED ✅

4 passed in 0.XXs
```

That is your first green build. 🟢

---

### Step 8 — Commit

```bash
git add .
git status        # double-check .env is NOT listed
git commit -m "Phase 2: HAL interface and SimDriver with 4 passing tests"
```

---

## 📁 New Files in Phase 2

| File | Purpose |
|------|---------|
| `src/hal/interface.py` | `HardwareInterface` ABC — 4 abstract methods |
| `src/drivers/sim_driver.py` | `SimDriver` — fake motors, IMU, camera |
| `src/drivers/real_driver.py` | `RealDriver` stub — raises `NotImplementedError` |
| `tests/conftest.py` | Empty — helps pytest find `src/` |
| `tests/test_sim_driver.py` | 4 unit tests for `SimDriver` |

Also updated:
- `pyproject.toml` — `numpy`, `pytest`, `pythonpath = ["."]`

---

## ⚠️ Common Mistakes

| Mistake | Fix |
|---------|-----|
| Forgot `@abstractmethod` | Python won't enforce implementation — add it above every method in the ABC |
| Method name typo in `SimDriver` | You get `TypeError: Can't instantiate abstract class` — read the error, find the misspelled method |
| `import numpy` fails | Run `uv add numpy` first |
| `ModuleNotFoundError: No module named 'src'` | Add `pythonpath = ["."]` to `pyproject.toml` and check `conftest.py` exists in `tests/` |
| `SimDriver` imports from `RealDriver` | Never — they must be fully independent, only `HardwareInterface` connects them |

---

## ✅ Phase 2 Success Checklist

- [ ] 🟢 `uv run pytest tests/ -v` → **4 passed** in green
- [ ] 🟢 `HardwareInterface()` → `TypeError: Can't instantiate abstract class` (ABC is working)
- [ ] 🟢 `SimDriver` manual test prints all expected lines
- [ ] 🟢 `src/hal/interface.py` has 4 abstract methods with `@abstractmethod`
- [ ] 🟢 `src/drivers/real_driver.py` exists with `NotImplementedError` stubs
- [ ] 🟢 `pyproject.toml` has `numpy`, `pytest`, and `pythonpath`
- [ ] 🟢 `git log` shows 2 commits — Phase 1 skeleton + Phase 2 HAL

---

## 🎊 What You Have After Phase 2

The robot brain now has a **stable, tested surface** to talk to.

- 🏗️ A clean architecture — interface separated from implementation
- 🤖 A fake driver that makes all future code testable on your laptop today
- 🔒 A real driver stub that will accept the Pi hardware in Phase 10 — zero rework
- 🟢 Your first passing test suite — green builds from here on

This is not beginner code. This is how professional robotics teams structure their software. 🏆

---

## 🎉 When Done

Tell me **"Phase 2 done!"** and we move to **Phase 3 — Safety Layer & Mode State Machine** 🛡️

In Phase 3 you will:
- Write the `SafetyLayer` module that every motor command must pass through
- Build the mode state machine: `Normal → JARVIS → Remote → Test → Safe/Park`
- Prove the watchdog timer, speed limits, and emergency stop all work — with tests

The safety layer is built **before** any real robot logic. That is not an accident.

---

*Phase 2 — HAL & Fake Drivers*
